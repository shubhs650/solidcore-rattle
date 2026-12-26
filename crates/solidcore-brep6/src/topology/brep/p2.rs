// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep1::topology::brep::p2::*;
pub(crate) use ::solidcore_brep2::topology::brep::p2::*;
pub(crate) use ::solidcore_brep3::topology::brep::p2::*;
use crate::methods::*;

use std::collections::BTreeMap;

use crate::curve::curve::p2::is_curve_class;
use crate::curve::curve::{p8::CurveIntersectOptions, Curve, CurveKind};
use crate::error::query::QueryFailure;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, native_failure, EntityRef, Failure, Result, SolidError, SM_ERR,
    SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::{self, BREP_TYPE};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::{MarkLock, ALL_MARKS};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::Solution;
use crate::geom::tol::{zone_tol3d, ZONE_TOL_3D};
use crate::geom::tree::NodeGeomType;
use crate::heal::gap::{EdgeEdgeGap, VertexEdgeGap};
use crate::intersect::curve_class::p1::{CurveClassification, IntervalPosition};
use crate::intersect::curve_class::p6::MergeIntervalBrep;
use crate::intersect::curve_class::p7::CoincidentMaybe;
use crate::intersect::curve_class::ClassificationInit;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::query::edge as qedge;
use crate::query::face::p1 as qface1;
use crate::query::face::p2::{curve_on_classify_mut, CurveOnClassifyBrep};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::topology::brep::p1;
use crate::topology::brep_cache::{self, BrepCache, CacheObject, CacheSource};
use crate::topology::edge::{
    self, AttributeFilter, NotificationStores, NotifyEnv, NotifyState, SetCurveOptions,
};
use crate::topology::edgeuse::p1::{self as eu1, UvTrimCurveArg};
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::face::p3 as face3;
use crate::topology::shell::{self, ShellMembers, ShellType};
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::Marks;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    vertex, Brep, BrepEdit, BrepId, Edge, EdgeId, Edgeuse, EdgeuseId, EdgeuseOwner, FaceId,
    ObjectHandle, RegionId, Shell, ShellId, Vertex, VertexId, Vertexuse, VertexuseId,
    VertexuseOwner,
};

/// `RayFire`: fires a ray from `start` along `direction` through the B-rep (solver
/// operation `SM_SO_RAYFIRE` on the B-rep with its `cache`; `brep_id`, `keys` and
/// `owner_of` as in [`BrepObjects`](crate::topology::brep_cache::BrepObjects)) and classifies
/// the start point: the infinite region (or the first region when there is none) when
/// nothing is hit, else the region [`local_curve_sector`] finds stepping back from the
/// closest, lowest dimensional hit along the ray. `answer_limit` bounds the distance
/// searched (`pOptAnswerLimit`).
///
/// # Errors
///
/// `SM_ERR` when the best hit is closer than `SM_EFF_ZERO * (1 + max |start|)`, and (not
/// upstream) [`QueryFailure::TangentAlongEdge`] when it is on a curved edge the ray grazes
/// ([`ray_grazes_edge`]), and (not upstream) [`QueryFailure::RayAlongFace`] when it reaches
/// a non-wire edge in the surface of one of the edge's faces, and (not upstream)
/// [`QueryFailure::VertexSectorsDisagree`] when it is on a vertex whose edges and faces vote
/// for different regions ([`local_curve_sector`]; [`ray_fire_kept`] returns that hit with no
/// region instead), so the caller fires another ray;
/// errors of the B-rep box, the solve, the classification load and [`local_curve_sector`];
/// [`SolidError::Unported`] from the callees.
#[allow(clippy::too_many_arguments)] // one upstream routine
pub fn ray_fire(
    k: &Kernel,
    b: &mut Brep,
    brep_id: BrepId,
    cache: &BrepCache,
    keys: &dyn Fn(CacheObject) -> ObjectRef,
    owner_of: &dyn Fn(ObjectRef) -> Option<ObjectRef>,
    start: Point3,
    direction: Vec3,
    ray_zone_tol_3d: f64,
    answer_limit: Option<f64>,
) -> Result<RayFireResult> {
    ray_fire_with_solver(
        k,
        b,
        start,
        direction,
        ray_zone_tol_3d,
        answer_limit,
        SplitVertexVote::Refuse,
        |mut b, point, options| {
            let identity = crate::query::brep::BrepIdentity {
                brep_id,
                keys,
                owner_of,
            };
            crate::query::brep::solve_mutable_brep_point(
                k,
                b.edit()?,
                &identity,
                cache,
                point,
                options,
            )
        },
    )
}

/// [`ray_fire`] whose solve finds the face surface caches `faces` holds from earlier solves
/// of `b` in the same state, and keeps those it makes for the next
/// ([`crate::query::brep::solve_mutable_brep_point_kept`]; upstream's
/// `smsurf_GetSurfaceCache` finds a face's cache an earlier ray fire made): the same answer,
/// without each face's trimmed cache made again for each ray. (Not upstream) It answers the
/// ray's hit: at a vertex hit whose votes name more than one region the hit is returned
/// with no region (`region` `None`) instead of [`QueryFailure::VertexSectorsDisagree`]. Its
/// caller, the body's ray fire, reads the hit alone; the point classification and region
/// nesting, which read the region, fire their next ray on the refusal.
///
/// # Errors
///
/// As [`ray_fire`], except [`QueryFailure::VertexSectorsDisagree`].
#[allow(clippy::too_many_arguments)] // one upstream routine
pub fn ray_fire_kept<'e>(
    k: &Kernel,
    b: impl Into<BrepEdit<'e>>,
    brep_id: BrepId,
    cache: &BrepCache,
    faces: &crate::query::brep::KeptFaceCaches,
    keys: &dyn Fn(CacheObject) -> ObjectRef,
    owner_of: &dyn Fn(ObjectRef) -> Option<ObjectRef>,
    start: Point3,
    direction: Vec3,
    ray_zone_tol_3d: f64,
    answer_limit: Option<f64>,
) -> Result<RayFireResult> {
    ray_fire_with_solver(
        k,
        b,
        start,
        direction,
        ray_zone_tol_3d,
        answer_limit,
        SplitVertexVote::KeepHit,
        |b, point, options| {
            let identity = crate::query::brep::BrepIdentity {
                brep_id,
                keys,
                owner_of,
            };
            crate::query::brep::solve_mutable_brep_point_kept(
                k, b, &identity, cache, faces, point, options,
            )
        },
    )
}

// ---- merging curves into faces ------------------------------------------------------------

/// What [`merge_curves_on_surface`] needs of the caller's classification handles, on
/// top of [`CurveOnClassifyObjects`](crate::query::face::p2::CurveOnClassifyObjects) (which includes [`ClassGeometry`]) and
/// [`MergeIntervalBrep`]: the adapter holds the B-rep the curves merge into, which
/// upstream's `MergeIntervals` edits through the classification's topology pointers.
pub trait MergeCurvesObjects<O: ClassObject + 'static>:
    CurveOnClassifyBrep<O> + MergeIntervalBrep<O>
{
    /// The edge behind an edge handle (an interval's `m_vMid.GetObject()`).
    fn edge_of(&self, object: O) -> Option<EdgeId>;
    /// The face behind a face handle (a new face of `MergeIntervals`).
    fn face_of(&self, object: O) -> Option<FaceId>;
}

/// `MergeCurvesOnSurface`: merges the 3D `curves` (with optional UV curves
/// `uv_curves`, one entry per curve, `None` for upstream's null entry; used on the first
/// face only) lying on the surface of `face` into the
/// face, splitting it (and the faces split off it) into new faces. Curves shorter than
/// `tolerance` are skipped. Each curve is classified against each face
/// in place ([`curve_on_classify_mut`]), coincident-maybe intervals are squeezed, the
/// intervals are merged into the B-rep `objects` holds ([`crate::query::face::p2::FaceBrep::brep`], edited through
/// [`MergeIntervalBrep`]; a failed merge is ignored, as upstream \[B674\]) and the edges
/// the curve classifies to are collected. The context's `DoingBoolean` flag is set for
/// the duration.
///
/// # Errors
///
/// `SM_ERR` when editing is not enabled or a coincident-maybe test is `UNSURE`;
/// errors of the classification; [`SolidError::InvalidInput`] for a curve handle that
/// does not resolve or a missing UV curve; those of `ConnectIntervals` and
/// `MergeIntervals`; [`SolidError::Unported`] from the curve classification constructor
/// (its `ReSet`, `intersect.curve_class_p2`), from `AreCoincidentMaybe`'s edge branch,
/// and from the graph edits `MergeIntervals` defers.
#[allow(clippy::too_many_arguments)]
pub fn merge_curves_on_surface<O: ClassObject + Copy + 'static>(
    k: &mut Kernel,
    objects: &mut impl MergeCurvesObjects<O>,
    face: FaceId,
    tolerance: f64,
    curves: &[O],
    uv_curves: Option<&[Option<O>]>,
    options: MergeCurvesOptions<O>,
) -> Result<MergedCurves> {
    // check state - m_bEditingEnabled must be on
    if !objects.brep().editing_enabled() {
        return Err(SolidError::topology(OP, TopologyFailure::EditingDisabled));
    }

    let saved = k.context.doing_boolean();
    k.context.set_doing_boolean(true);
    let res = merge_curves_body(k, objects, face, tolerance, curves, uv_curves, options);
    k.context.set_doing_boolean(saved);
    res
}

#[allow(clippy::too_many_arguments)]
fn merge_curves_body<O: ClassObject + Copy + 'static>(
    k: &mut Kernel,
    objects: &mut impl MergeCurvesObjects<O>,
    face: FaceId,
    tolerance: f64,
    curves: &[O],
    uv_curves: Option<&[Option<O>]>,
    options: MergeCurvesOptions<O>,
) -> Result<MergedCurves> {
    let mut out = MergedCurves::default();
    let surface = objects.face_surface(face);

    // init queue of Faces to be merged with curves - later, gets children faces when
    // pFace is split
    let mut faces_to_merge = vec![face];

    // iter every input curve - check to see if the curves need to be split
    for (ii, &curve_h) in curves.iter().enumerate() {
        let curve = ClassGeometry::curve(&*objects, curve_h)
            .ok_or(null_deref("unresolved curve handle"))?;

        // skip very short curves (gwc:this is tolerance bug waiting to happen)
        let natural = curve.natural_interval();
        if curve.approximate_length(k, &natural, 10, false)?.0 < tolerance {
            continue;
        }

        // for every face that could be split by curves
        let mut jj = 0;
        while jj < faces_to_merge.len() {
            let f = *faces_to_merge.get(jj).ok_or(null_deref("face queue"))?;

            // on first face iter - get UVCurve if given
            let uv_curve = match (uv_curves, jj) {
                (Some(uv), 0) => *uv.get(ii).ok_or(null_deref("missing UV curve"))?,
                _ => None,
            };

            // classify the curve against the surface->Face
            let mut cc = new_curve_classification(k, curve_h, &natural, uv_curve, tolerance)?;

            // for SSS_XSect refinement
            cc.set_intersect_data(surface, options.intersection_surface, None, true, None);

            // classify the curve against the surface->Face
            let _modified = curve_on_classify_mut(
                k,
                f,
                objects,
                true,
                &mut cc,
                options.use_projection,
                false,
                options.uv_space_okay,
            )?;

            // First remove coincident maybe segments from every classification segment
            let mut kk = 0;
            while kk < cc.size() {
                // squeeze coincident maybe intervals
                let (coin, pos) = cc.are_coincident_maybe(k, &*objects, &cc, kk, false)?;
                if coin == CoincidentMaybe::Unsure {
                    // This signals an unrecoverable error.
                    return Err(SolidError::topology(
                        OP,
                        TopologyFailure::CoincidenceUndecided,
                    ));
                }
                if coin == CoincidentMaybe::Fixable {
                    connect_intervals(&mut cc, kk, pos)?;
                }
                kk += 1;
            }

            // merge classified intersection curve segments into this Brep
            // Don't SER on failure for one curve. Merge the rest. [B674]
            // (the new faces made before a failure are kept, as upstream's list)
            let (new_faces, r) = merge_intervals(k, objects, &mut cc)?;
            if let Err(e) = r {
                if e.is_unported_or_cancelled() {
                    return Err(e);
                }
            }

            // save new faces and intersection segments that classify to edges in output
            // arrays
            out.new_faces.extend_from_slice(&new_faces);
            let at = jj + 1;
            faces_to_merge.splice(at..at, new_faces.iter().copied());
            jj += new_faces.len();

            // place all edges classifying to input curve into rEdges output array
            for ivl in cc.intervals() {
                if ivl.mid.point_class() == PointClassType::Edge {
                    let e = ivl
                        .mid
                        .object()
                        .and_then(|o| objects.edge_of(o))
                        .ok_or(null_deref("edge interval without edge"))?;
                    out.edges.push(e);
                }
            }
            jj += 1;
        }
    }

    // all done
    Ok(out)
}

/// `MergeIntervals(&newFaces, NULL, NULL, pFace)` (unit `intersect.curve_class_p5`,
/// `bVerticesOnly` default `FALSE`; the debug-only face argument is not passed): the new
/// faces, also those made before a failure (upstream's list is filled as faces are
/// made), with its status.
fn merge_intervals<O: ClassObject + Copy + 'static>(
    k: &mut Kernel,
    objects: &mut impl MergeCurvesObjects<O>,
    cc: &mut CurveClassification<O>,
) -> Result<(Vec<FaceId>, Result<()>)> {
    let (merged, r) = match cc.merge_intervals_mut_with_partial(k, objects, false) {
        Ok(m) => (m, Ok(())),
        Err(e) => (*e.merged, Err(e.error)),
    };
    let faces = merged
        .faces
        .into_iter()
        .map(|o| {
            objects
                .face_of(o)
                .ok_or(null_deref("new face handle without face"))
        })
        .collect::<Result<_>>()?;
    Ok((faces, r))
}
