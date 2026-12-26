// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmFace`, part 4: the upward-use getters (B-rep, edges, vertices, loop uses, vertex
//! uses, edge uses of the primary face use), the connection test, the line/face
//! intersection, the vertex sector a curve leaves into, and the seam check of faces on
//! periodic surfaces.
//!
//! Upstream: `source/SMLib/src/SmFace.cpp`, `source/SMLib/inc/SmFace.h`.
//!
//! | Rust                                         | Upstream                                     |
//! |----------------------------------------------|----------------------------------------------|
//! | [`brep`]                                     | `SmFace::GetBrep`                            |
//! | [`edges`]                                    | `SmFace::GetEdges`                           |
//! | [`vertices`]                                 | `SmFace::GetVertices`                        |
//! | [`upward_loopuses`]                          | `SmFace::GetUpwardLoopuses`                  |
//! | [`has_loopuses`]                             | (solidcore) `GetUpwardLoopuses` not empty    |
//! | [`upward_vertexuses`]                        | `SmFace::GetUpwardVertexuses`                |
//! | [`upward_edgeuses`]                          | `SmFace::GetUpwardEdgeuses`                  |
//! | [`is_connected_to`]                          | `SmFace::IsConnectedTo`                      |
//! | [`global_line_intersect`], [`global_line_intersect_held`] | `SmFace::GlobalLineIntersect`  |
//! | [`find_vertex_sector`], [`VertexSector`], [`FindVertexSectorArgs`] | `SmFace::FindVertexSector` |
//! | [`has_seam_problem`], [`SeamCheck`], [`HasSeamProblemOptions`] | `SmFace::HasSeamProblem`  |
//! | [`BrepSeamObjects`], `merge_seam_intervals` (crate) | the `SmObject`s of `HasSeamProblem` / `SplitAtSeam`'s `MergeIntervals` |
//! | [`ClassifyProblem`]                          | `SmClassifyProblem` (`SmCurveClass.h`)       |
//! | [`assert_test_face37`]                       | `sm_AssertTestFace37` (file static)          |
//! | `loop_sample_uv_point` (private)             | `sm_GetLoopSampleUVPoint` (file static)      |
//!
//! Deviations:
//! - **Object model.** As [`super::p1`]: free functions over the [`Brep`]'s arenas,
//!   out-parameters are return values. Where upstream dereferences null (a loop use
//!   without face use in `IsConnectedTo`, a face without face uses or a face use
//!   without shell for a shell or region target, a face without surface, an edge use
//!   without edge or CW neighbour) the port returns [`SolidError::InvalidInput`].
//! - **Null entries.** Upstream's getters append whatever the loop uses hold, null
//!   pointers included. A null edge, vertex, vertex use (of an edge use) or face use
//!   face is [`SolidError::InvalidInput`] here, so the outputs hold ids only.
//! - **Attribute filters** (`pOptAttributeId`) are a predicate over the entity, as in
//!   [`crate::topology::loopuse`].
//! - **`GetBrep`** returns the arena B-rep when the face's upward face use reaches a
//!   region on the B-rep's region list, as [`crate::topology::shell::shell_brep`].
//! - **`GlobalLineIntersect`.** The surface's solutions are those of
//!   [`Surface::global_line_intersect`] with the caller's `surface` handle as object
//!   (upstream's surface pointer); [`global_line_intersect_held`] keeps the surface's
//!   cache in the caller's [`HeldSolveCache`] across calls, as upstream keeps it on the
//!   surface. [`global_line_intersect`] builds the surface's cache with the face
//!   ([`crate::query::face::p2::face_surface_cache`], `GetFace()` of the trimmed
//!   cache) when the solve fetches it, so the solve runs on the face's trimmed tree;
//!   the trimmed cache names the surface `EntityRef::Face(f)` (upstream's
//!   `m_cpSurface`, which every node's `mBA_pSurface` becomes after the build; the
//!   leaf solves compute their polar boxes on it). The solve gets the cache with
//!   every handle naming `surface` ([`SurfaceCache::map_handles`]: the line solve
//!   reads only node classes, boxes and the cache surface), its `sm_IsPointValid`
//!   runs the trimmed cache's `PointTest` (a face classification,
//!   [`TrimSrfCache::point_test_in`]), its coincidence check's point solve (a line that may
//!   lie on the surface) runs the fast drop's trim test on the face
//!   (`live_face_fast_drop_test`; upstream's surface reaches its face through `GetFace`),
//!   and `SmFace::PointClassify` of the single values gets the trimmed cache
//!   itself (upstream finds it on the surface). The held variant and
//!   `sm_FaceClassifyUVLine` classify without it. `SmFace::PointClassify` gets the face's tolerance
//!   options as `query.face_p2`'s callers pass them; its status is ignored as
//!   upstream ignores it ([`SolidError::Unported`], `InvalidInput` and `NotFound`
//!   propagate). A range whose `sm_FaceClassifyUVLine` returns no interval reads
//!   `sCC[0]` of an empty array upstream (UB-180); the port
//!   returns `InvalidInput`.
//! - **Zone tolerances.** `GlobalLineIntersect` and `FindVertexSector` take an
//!   `SmZoneTol3d` by value; the `f64` here is converted as that constructor does
//!   ([`tol::zone_tol3d`]: `fabs`, [`tol::USE_DEFAULT`] -> the system zone tolerance).
//! - **`FindVertexSector`'s interval** starts as the curve's natural interval and takes
//!   the orientation's ends through `SetMinMax`, whose failure on a reversed pair is
//!   ignored as upstream (the natural interval stays).
//! - **`FindVertexSector` of a 2D curve** lifts it onto an evaluation snapshot of the
//!   face's concrete surface as a [`CrvOnSurf`] (upstream's `SetAll` takes any
//!   `SmSurface`). The shim passes the edge's 3D curve, so the UV lift is covered by
//!   a Rust regression rather than the native corpus.
//! - **`FindVertexSector`** returns [`VertexSector`]. The out-of-scope `sSurfDomain` of
//!   the 3D branch is reproduced: it is the natural UV domain only on the pass that first
//!   fetches the poles, and an empty extent on later passes, as upstream (a block-local
//!   `SmExtent2d` declared in the loop; WR-177). The seam curves of the closure checks are built
//!   once and dropped at the end (`SmObjDelete`). Statuses upstream ignores
//!   (`NormalizedEvaluate` of the CW neighbour, `DropPoint`, the curve `Evaluate`) are
//!   ignored, keeping [`SolidError::Unported`]; a failed `SER` returns its error.
//! - **`HasSeamProblem`** returns [`SeamCheck`]. Its stage-2 face properties branch
//!   returns `SM_SUCCESS` (`1000`) as its `SmBoolean`, so `has_problem` is `true` there
//!   whatever the properties found, as upstream (WR-176). A seam curve
//!   `CreateSeamCurve` does not make is [`SolidError::InvalidInput`] before any use,
//!   where upstream classifies the NULL curve (UB-253, #519); its periodicity flags are
//!   `bool`, so the port always builds the seam, as upstream does for `TRUE`.
//! - **Face tolerance.** `SmTol::GetZoneTol3d` of a face-owned surface is the face's
//!   `GetTolerance`, which the surface layer cannot reach (`topology.face_p2` stubs
//!   there). `FindVertexSector` passes the face's tolerance explicitly to `IsOnSeam`
//!   and to the pole search of `GetSingularities` / `IsSingularity`; the surface calls
//!   without such an argument (`IsClosed`, `IsPeriodic`, the line intersection) still
//!   return [`SolidError::Unported`] for a face-owned surface.
//! - **Seam curves.** Upstream's seam classifications own their seam curves. Here
//!   the U seam and its UV curve are the caller's temporaries 0 and 1, the V seam's 2
//!   and 3, and [`SeamCheck`] returns the curves (`seam_u`, `seam_v`). The copies
//!   `SetProps_Stage2` keeps in the face properties hold the handles only: a later
//!   caller that resolves their curves needs the curves of the `SeamCheck`.
//!   `SplitAtSeam`'s merges (`merge_seam_intervals`) rebuild them from the face's
//!   surface as this function builds them. Not upstream (tangency-labs/solidcraft#11574):
//!   a native cone's seam meets the face's edges as its ruling ([`Surface::seam_ruling`],
//!   the seam parameter for parameter), which the classification intersects in the seam's
//!   place ([`ClassGeometry::intersect_curve`]); everything else reads the seam itself.
//! - **[`BrepSeamObjects`] as merge objects.** Over `&mut Brep`
//!   ([`BrepSeamObjects::for_merge`]) they are the [`MergeIntervalBrep`] of
//!   `SplitAtSeam`'s `MergeIntervals`: its edits notify into the objects' own empty
//!   records under [`crate::topology::loopuse`]'s identities (a split edge's new curve
//!   in a kind of its own), and a vertex/face gap is the vertex use's cached one,
//!   since the merge holds the kernel mutably.
//! - **`HasSeamProblem` and `SetProps_Stage2`** call each other upstream. Without stage 2
//!   face properties the port runs [`FaceProps::set_props_stage2_with`] with this
//!   function (and the caller's classification objects) as its seam call, passing the
//!   properties' closed flags (an `UNSURE` flag reads as `TRUE`) and the properties
//!   themselves, as `SetProps_Stage2` does. The seam curves are temporaries of the
//!   caller's handle type ([`ClassObject::temporary`]).
//!   Mutable healer callers carry explicit query state through both directions and
//!   retain the vertex/face and edge/face gap-cache updates, including error paths.
//! - **`sm_FaceClassifyUVLine` and `SmFace::SectorClassifyCurveOn`** call
//!   `query::face::p3`; the UV line's classification handles are `topology::face::p2`'s.
//! - **`ClassifyProblem`** is the co-port of `query.face_p1` (re-exported).
//! - **`GetLoopCrossings`** (`intersect.curve_class_p4`) returns its touch lists, which
//!   `HasSeamProblem` stores in the face properties' U or V lists; its status is ignored
//!   as upstream (an ignored error leaves both lists empty, as its own initialisation
//!   does). Not upstream (tangency-labs/solidcraft#11574): it runs only when something
//!   reads the lists. Properties `HasSeamProblem` makes for itself and drops
//!   (`FaceProps::touch_lists_read` false) are read only by its doubly periodic cases, so
//!   on a surface periodic in one direction the classification leaves them empty. The
//!   lists change no classification and no seam verdict there. With
//!   `Kernel::memoize_curve_caches` off they are collected anyway.
pub(crate) use ::solidcore_geometry4::topology::face::p4::*;
pub(crate) use ::solidcore_geometry6::topology::face::p4::*;
pub(crate) use ::solidcore_brep1::topology::face::p4::*;
pub(crate) use ::solidcore_brep3::topology::face::p4::*;
pub(crate) use ::solidcore_brep5::topology::face::p4::*;
use crate::methods::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{self, SmallTopoType};
use crate::geom::vector2d::Point2;
use crate::heal::face_props::{FaceProps, HealerOpType, LoopObject, PropStage, Tri};
use crate::intersect::curve_class::p1::{CrvDirOnFaceType, CurveClassification, CurveInterval};
use crate::intersect::curve_class::p5::{ClassGeometryMut, MergedTopology, PartialMergeError};
use crate::intersect::curve_class::p6::{MergeContext, MergeIntervalBrep};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::profile::profile_scope;
use crate::query::face::p2::{
    curve_on_classify_mut, face_cache_tree, face_surface_cache, point_classify, BrepCacheFace,
    CurveOnClassifyBrep, CurveOnClassifyCache, CurveOnClassifyObjects, FaceBrep, FaceSurfaceCache,
    PointClassifyOptions, SnapshotObjects,
};
use crate::surface::surface::p5::{within_a_pole, SS_NONE, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::surface::surface::p8::{FaceSolveCache, HeldSolveCache};
use crate::surface::surface::Surface;
use crate::surface::surface_cache::SurfaceCache;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::surface::volume::Volume;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::face::p1::SeamProblem;
use crate::topology::face::p2::{
    review_start_and_stop_on_seam_crv_classifies, UvLineHandle, UvLineObjects,
};
use crate::topology::loopuse::{self, AttributeFilter};
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId, LoopuseId, VertexId, VertexuseId};

/// `sm_FaceClassifyUVLine(face, start, end, tol, classification)`: the face
/// classification of the UV line from `start` to `end`, parameterised over `[0, 1]`
/// (its intervals; the status is the error).
fn face_classify_uv_line(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    start: Point2,
    end: Point2,
    tol: f64,
) -> Result<UvLineIntervals> {
    let mut objects = UvLineObjects::new(b, f);
    let mut cc = CurveClassification::new(k);
    crate::query::face::p3::face_classify_uv_line_mut(
        k,
        f,
        &mut objects,
        start,
        end,
        tol,
        &mut cc,
    )?;
    Ok(cc.intervals().to_vec())
}

/// Methods of [`TrimmedFace`] that need more than its own crate has.
pub trait TrimmedFaceInBrep6<'a>: Sized {
    fn v_spans(&mut self, u: f64) -> Result<Vec<[f64; 2]>>;
}

impl<'a> TrimmedFaceInBrep6<'a> for TrimmedFace<'a> {
    /// The spans of this iso-u line inside the face, in ascending v order.
    ///
    /// # Errors
    /// Non-finite input or failure to classify the line against the trim curves.
    fn v_spans(&mut self, u: f64) -> Result<Vec<[f64; 2]>> {
        self.kernel.check_cancelled(OP)?;
        if !u.is_finite() {
            return Err(null("non-finite face parameter"));
        }
        let [[u0, u1], [v0, v1]] = self.uv_bounds();
        if !(u0..=u1).contains(&u) {
            return Ok(Vec::new());
        }
        if self.rectangular {
            return Ok(vec![[v0, v1]]);
        }
        let intervals = face_classify_uv_line(
            self.kernel,
            self.brep,
            self.face,
            Point2::new(u, v0),
            Point2::new(u, v1),
            tol::zone_tol3d(self.kernel, tol::USE_DEFAULT),
        )?;
        Ok(intervals
            .iter()
            .filter(|i| i.mid.point_class() == PointClassType::Face)
            .filter_map(|i| {
                let at = |t: f64| v0 + t.clamp(0.0, 1.0) * (v1 - v0);
                let low = at(i.interval.min());
                let high = at(i.interval.max());
                (low < high).then_some([low, high])
            })
            .collect())
    }
}

/// `GlobalLineIntersect`: the intersections of the line `line_point + t * line_vector`
/// (bounded by `line_interval` when given) with the face: the solutions of the face's
/// surface over `uv_domain` (all of them, `bFireRay` off), keeping the single values whose
/// UV point classifies to the face and replacing each range by its subranges whose
/// middle classifies to the face (parameters interpolated linearly); with `fire_ray`
/// only the first. Each solution holds the line parameter then the surface `(u, v)`.
///
/// # Errors
///
/// Those of [`Surface::global_line_intersect`] (returned as upstream returns the
/// surface's status) and of the face classifications;
/// [`SolidError::InvalidInput`] for a face without surface (upstream dereferences null)
/// and for a range whose UV line classification has no interval.
///
/// [`Surface::global_line_intersect`]: crate::surface::surface::Surface::global_line_intersect
#[allow(clippy::too_many_arguments)]
pub fn global_line_intersect<O: SolutionObject>(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    surface: O,
    uv_domain: &Extent2d,
    line_point: Point3,
    line_vector: Vec3,
    line_interval: Option<&Extent1d>,
    fire_ray: bool,
    src_zone_tol_3d: f64,
) -> Result<SolutionArray<O>> {
    global_line_intersect_with(
        k,
        b,
        f,
        surface,
        None,
        uv_domain,
        line_point,
        line_vector,
        line_interval,
        fire_ray,
        src_zone_tol_3d,
    )
}

/// [`global_line_intersect`] with the face surface's cache kept by the caller in
/// `held` across calls, as upstream keeps it on the surface (see
/// [`Surface::global_line_intersect_held`]). `held` must only be used with this face,
/// whose surface the caller does not change between the calls, and the same `surface`
/// handle.
///
/// # Errors
///
/// As [`global_line_intersect`].
///
/// [`Surface::global_line_intersect_held`]: crate::surface::surface::Surface::global_line_intersect_held
#[allow(clippy::too_many_arguments)]
pub fn global_line_intersect_held<O: SolutionObject>(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    surface: O,
    held: &mut HeldSolveCache<O>,
    uv_domain: &Extent2d,
    line_point: Point3,
    line_vector: Vec3,
    line_interval: Option<&Extent1d>,
    fire_ray: bool,
    src_zone_tol_3d: f64,
) -> Result<SolutionArray<O>> {
    global_line_intersect_with(
        k,
        b,
        f,
        surface,
        Some(held),
        uv_domain,
        line_point,
        line_vector,
        line_interval,
        fire_ray,
        src_zone_tol_3d,
    )
}

/// The body of [`global_line_intersect`] and [`global_line_intersect_held`].
#[allow(clippy::too_many_arguments)]
fn global_line_intersect_with<O: SolutionObject>(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    surface: O,
    held: Option<&mut HeldSolveCache<O>>,
    uv_domain: &Extent2d,
    line_point: Point3,
    line_vector: Vec3,
    line_interval: Option<&Extent1d>,
    fire_ray: bool,
    src_zone_tol_3d: f64,
) -> Result<SolutionArray<O>> {
    // the double becomes the `SmZoneTol3d` parameter: `fabs`, and `SM_USE_DEFAULT` -> the
    // system zone tolerance
    let src_zone_tol_3d = tol::zone_tol3d(k, src_zone_tol_3d);

    // First find the solutions with the underlying surface
    // Note: pass False as the bFireRay argument, otherwise it will return
    // only the first hit in the surface, and that might not be in this Face.
    let face_surface = b
        .face(f)?
        .surface
        .as_ref()
        .ok_or_else(|| null("GlobalLineIntersect: face without surface"))?
        .clone_for_evaluation()?;
    // A surface with a face solves on the face's trimmed cache, kept on the surface:
    // a cache held by the caller stands only for a surface without face.
    let held = match held {
        Some(held) if face_surface.face()?.is_none() => Some(held),
        _ => None,
    };
    let mut solutions = if let Some(held) = held {
        face_surface.global_line_intersect_held(
            k,
            surface,
            held,
            uv_domain,
            line_point,
            line_vector,
            line_interval,
            false,
            src_zone_tol_3d,
        )?
    } else {
        let mut face_cache = FaceLineCache {
            b: &mut *b,
            f,
            surface,
            trim: None,
            fast_drop_on: None,
        };
        let solutions = face_surface.global_line_intersect_built(
            k,
            surface,
            &mut face_cache,
            uv_domain,
            line_point,
            line_vector,
            line_interval,
            false,
            src_zone_tol_3d,
        );
        // the cache goes back to the surface (PointClassify below finds it there)
        if let Some(lease) = face_cache.trim.take() {
            lease.release();
        }
        solutions?
    };

    // If there are no solutions then return whatever the surface method returns.
    if solutions.is_empty() {
        return Ok(solutions);
    }

    // - Don't actually remove elements within the loop,
    //   just keep track of which ones will be removed.
    // - When adding elements, add just after the current one: should be in order.
    let mut removal_indices: Vec<usize> = Vec::new();

    // Now remove solutions that are not active on face
    let mut ii = 0usize;
    while ii < solutions.len() {
        let sol = solutions
            .get(ii)
            .copied()
            .ok_or_else(|| null("GlobalLineIntersect: solution index"))?;

        if sol.solution_type == SolutionType::SingleValue {
            // Get uv on surface
            let uv = Point2::new(sol.start.parameters[1], sol.start.parameters[2]);
            if classify_uv_point(k, b, f, uv, src_zone_tol_3d, None)? == PointClassType::Unknown {
                removal_indices.push(ii);
                ii += 1;
                continue;
            }
        } else if sol.solution_type == SolutionType::RangeOfValues {
            // Classify the Surface Range against the Face.
            // Remove the Surface Range solution and replace with
            // every curve interval that classifies to the Face.
            let crv_prm0 = sol.start.parameters[0];
            let crv_prm1 = sol.end.parameters[0];
            let uv_start = Point2::new(sol.start.parameters[1], sol.start.parameters[2]);
            let uv_end = Point2::new(sol.end.parameters[1], sol.end.parameters[2]);
            let cc = match face_classify_uv_line(k, b, f, uv_start, uv_end, src_zone_tol_3d) {
                Ok(cc) => Some(cc),
                Err(e) if must_propagate(&e) => return Err(e),
                Err(_) => None,
            };

            if let Some(cc) = cc {
                // If only a single solution, then the entire segment classified
                // the same, so just check the midpoint of that segment.
                let num_segs = cc.len();
                if num_segs <= 1 {
                    let first = cc
                        .first()
                        .ok_or_else(|| null("GlobalLineIntersect: empty UV line classification"))?;
                    if first.mid.point_class() != PointClassType::Face {
                        removal_indices.push(ii);
                    }
                    ii += 1;
                    continue;
                }

                // We will remove this one, and possibly add subsets of it.
                removal_indices.push(ii);

                // Insert just after the current segment.
                let mut insert_idx = ii + 1;
                for ivl in &cc {
                    if ivl.mid.point_class() == PointClassType::Face {
                        // Copy the whole surface range solution,
                        // and adjust start and end parameters.
                        let mut s = sol;
                        let t0 = ivl.interval.min();
                        let t1 = ivl.interval.max();

                        s.start.parameters[0] = crv_prm0 + t0 * (crv_prm1 - crv_prm0);
                        s.end.parameters[0] = crv_prm0 + t1 * (crv_prm1 - crv_prm0);

                        // Since the line is linear, we can just interpolate linearly.
                        let uv = uv_start + t0 * (uv_end - uv_start);
                        s.start.parameters[1] = uv.x;
                        s.start.parameters[2] = uv.y;

                        let uv = uv_start + t1 * (uv_end - uv_start);
                        s.end.parameters[1] = uv.x;
                        s.end.parameters[2] = uv.y;

                        solutions.insert_at(insert_idx, &s, 1);
                        insert_idx += 1;

                        // But: don't check this subset (that we just added) again
                        // on the next iteration.
                        ii += 1;
                    }
                } // end for each CurveClassification within this Range solution.
            } // end if sm_FaceClassifyUVLine() succeeded.
        } // end if Range solution
        ii += 1;
    } // end for each solution

    // Now remove the indicated elements, the higher ones first.
    for &jj in removal_indices.iter().rev() {
        solutions.remove_at(jj, 1);
    }

    // Now, if indicated, return only the first valid solution if more than one.
    if fire_ray && solutions.len() > 1 {
        solutions.set_size(1);
    }
    Ok(solutions)
}

// ---- vertex sector ---------------------------------------------------------------------

/// `SmClassifyProblem` (`SmCurveClass.h`), co-ported by `query.face_p1`.
pub(crate) use crate::query::face::p1::ClassifyProblem;

/// The caller's classification objects with the seam curve `HasSeamProblem` builds
/// (and its UV curve) as temporary curves.
pub struct WithSeam<'a, R, O> {
    inner: R,
    seam: Option<(O, &'a Curve)>,
    seam_uv: Option<(O, &'a Curve)>,
    /// Not upstream: the seam's ruling ([`Surface::seam_ruling`]), which the edge
    /// intersection takes in the seam's place ([`ClassGeometry::intersect_curve`]).
    seam_ruling: Option<&'a Curve>,
}

impl<R: crate::reference::Reference, O: ClassObject + 'static> ClassGeometry<O> for WithSeam<'_, R, O>
where
    R::Target: ClassGeometry<O>,
{
    fn curve(&self, o: O) -> Option<&Curve> {
        for (h, c) in [self.seam, self.seam_uv].into_iter().flatten() {
            if h == o {
                return Some(c);
            }
        }
        self.inner.target().curve(o)
    }
    fn intersect_curve(&self, o: O) -> Option<&Curve> {
        match (self.seam, self.seam_ruling) {
            (Some((h, _)), Some(ruling)) if h == o => Some(ruling),
            _ => self.inner.target().intersect_curve(o),
        }
    }
    fn surface(&self, o: O) -> Option<&Surface> {
        self.inner.target().surface(o)
    }
    fn volume(&self, o: O) -> Option<&Volume> {
        self.inner.target().volume(o)
    }
    fn point(&self, o: O) -> Option<Point3> {
        self.inner.target().point(o)
    }
    fn classification_vertex_point(&self, vertex: O) -> Option<Point3> {
        self.inner.target().classification_vertex_point(vertex)
    }
    fn topology_zone_tol_3d(&self, object: O) -> Option<f64> {
        self.inner.target().topology_zone_tol_3d(object)
    }
    fn vertex_face_gap(&self, vertex: O, surface: &Surface, face: Option<O>) -> Option<f64> {
        self.inner.target().vertex_face_gap(vertex, surface, face)
    }
    fn topology_entity(&self, object: O) -> Option<(&Brep, EntityRef)> {
        self.inner.target().topology_entity(object)
    }
    fn topology_handle(&self, entity: EntityRef) -> Option<O> {
        self.inner.target().topology_handle(entity)
    }
    fn topology_handle_in(&self, brep: &Brep, entity: EntityRef) -> Option<O> {
        self.inner.target().topology_handle_in(brep, entity)
    }
    fn owner_of(&self, owner: ObjectRef) -> Option<ObjectRef> {
        self.inner.target().owner_of(owner)
    }
}

impl<R: crate::reference::Reference, O: ClassObject + 'static> CurveOnClassifyObjects<O> for WithSeam<'_, R, O>
where
    R::Target: CurveOnClassifyObjects<O>,
{
    fn face(&self, f: FaceId) -> O {
        self.inner.target().face(f)
    }
    fn vertex(&self, v: VertexId) -> O {
        self.inner.target().vertex(v)
    }
    fn edge(&self, e: EdgeId) -> O {
        self.inner.target().edge(e)
    }
    fn vertexuse(&self, vu: VertexuseId) -> O {
        self.inner.target().vertexuse(vu)
    }
    fn edgeuse(&self, eu: EdgeuseId) -> O {
        self.inner.target().edgeuse(eu)
    }
    fn edge_curve(&self, e: EdgeId) -> O {
        self.inner.target().edge_curve(e)
    }
    fn trim_curve(&self, eu: EdgeuseId) -> O {
        self.inner.target().trim_curve(eu)
    }
    fn face_surface(&self, f: FaceId) -> Option<O> {
        self.inner.target().face_surface(f)
    }
    fn loop_id(&self, tgt_loop: O) -> Option<LoopId> {
        self.inner.target().loop_id(tgt_loop)
    }
}

impl<R: crate::reference::ReferenceMut, O: ClassObject + 'static> ClassGeometryMut<O> for WithSeam<'_, R, O>
where
    R::Target: ClassGeometryMut<O>,
{
    fn curve_mut(&mut self, o: O) -> Option<&mut Curve> {
        if [self.seam, self.seam_uv]
            .into_iter()
            .flatten()
            .any(|(h, _)| h == o)
        {
            // the seam curves are the classification's own (not edited)
            return None;
        }
        self.inner.target_mut().curve_mut(o)
    }
    fn topology_entity_mut(&mut self, o: O) -> Option<(&mut Brep, EntityRef)> {
        self.inner.target_mut().topology_entity_mut(o)
    }
}

impl<R: crate::reference::Reference, O> FaceBrep for WithSeam<'_, R, O>
where
    R::Target: FaceBrep,
{
    fn brep(&self) -> &Brep {
        self.inner.target().brep()
    }
}

impl<R: crate::reference::ReferenceMut, O: ClassObject + 'static> CurveOnClassifyBrep<O> for WithSeam<'_, R, O>
where
    R::Target: CurveOnClassifyBrep<O>,
{
    fn brep_mut(&mut self) -> &mut Brep {
        self.inner.target_mut().brep_mut()
    }
    fn classify_surface(&self, f: FaceId) -> Result<Option<&Surface>> {
        self.inner.target().classify_surface(f)
    }
    fn keeps_made_trim(&self, eu: EdgeuseId) -> Result<bool> {
        self.inner.target().keeps_made_trim(eu)
    }
}

impl<R: crate::reference::ReferenceMut, O: ClassObject + 'static> MergeIntervalBrep<O> for WithSeam<'_, R, O>
where
    R::Target: MergeIntervalBrep<O>,
{
    fn merge_context(&mut self, object: O) -> Option<MergeContext<'_, O>> {
        self.inner.target_mut().merge_context(object)
    }
    fn merge_context_with_curve_identity(
        &mut self,
        object: O,
    ) -> Option<crate::intersect::curve_class::p6::MergeContextWithIdentity<'_, O>> {
        self.inner.target_mut().merge_context_with_curve_identity(object)
    }
    fn growth_is_bounded(&self) -> bool {
        self.inner.target().growth_is_bounded()
    }
}

/// `pCrvClass->MergeIntervals(&faces, &edges, &vertices, this)` of
/// `SmFace::SplitAtSeam` on face `f`'s own B-rep ([`BrepSeamObjects::for_merge`]), for
/// the `dir` seam classification [`has_seam_problem`] made: the merge's status with its
/// partial output ([`CurveClassification::merge_intervals_mut`]). `vertices_only` is
/// upstream's `bMergeVerticesOnly` (`FALSE` in `SplitAtSeam`, `TRUE` in
/// `SmHealData::Fix_SplitEdgesAtSeam`); the merge's edits are notified through `notify`
/// when given ([`BrepSeamObjects::for_merge_notified`]).
///
/// Upstream's classification owns its seam curve; the port's names it with a
/// temporary handle ([`ClassObject::temporary`]), so the seam curve and its UV curve
/// are rebuilt here from the face's surface exactly as [`has_seam_problem`] builds
/// them (`CreateSeamCurve(dir, TRUE)`). A surface that makes no seam curve leaves the
/// temporaries unresolved (an invalid-input error of the merge).
///
/// # Errors
///
/// Those of [`BrepSeamObjects::for_merge`] (the merge's own failures come back as the
/// inner result).
pub(crate) fn merge_seam_intervals<O: LoopObject + 'static>(
    k: &mut Kernel,
    b: &mut Brep,
    notify: Option<&mut edge::NotifyEnv<'_>>,
    f: FaceId,
    dir: SurfParamType,
    c: &mut CurveClassification<O>,
    vertices_only: bool,
) -> Result<core::result::Result<MergedTopology<O>, PartialMergeError<O>>> {
    // (a failure to rebuild the seam leaves it unresolved, as above)
    let seam = match b.face(f)?.surface.as_ref() {
        Some(s) => s.create_seam_curve(k, dir, true).ok().flatten(),
        None => None,
    };
    let seam = seam.map(|s| (s.uv_curve().clone(), Curve::from(s)));
    let (ci, ui) = if dir == SurfParamType::V {
        SEAM_V_TEMPS
    } else {
        SEAM_U_TEMPS
    };
    let mut inner = match notify {
        Some(n) => BrepSeamObjects::for_merge_notified(
            b,
            f,
            edge::NotifyEnv {
                records: &mut *n.records,
                attributes: &mut *n.attributes,
                context: n.context.as_deref_mut(),
                key_of: n.key_of,
            },
        )?,
        None => BrepSeamObjects::for_merge(b, f)?,
    };
    let mut objects = WithSeam {
        inner: &mut inner,
        seam: seam
            .as_ref()
            .and_then(|(_, c)| O::temporary(ci, ClassObjectKind::Curve).map(|h| (h, c))),
        seam_uv: seam
            .as_ref()
            .and_then(|(uv, _)| O::temporary(ui, ClassObjectKind::Curve).map(|h| (h, uv))),
        seam_ruling: None,
    };
    Ok(c.merge_intervals_mut_with_partial(k, &mut objects, vertices_only))
}

/// `SmCurveClassification::GetLoopCrossings(loops, props, &counts,
/// &props->m_sRawTouchList<dir>, &props->m_sDoneTouchList<dir>)` (status ignored; the
/// counts are unused).
fn get_loop_crossings<O: LoopObject + 'static, G: ClassGeometry<O>>(
    k: &Kernel,
    geometry: &G,
    class: &CurveClassification<O>,
    loops: &[LoopId],
    props: &mut FaceProps<O>,
    dir: SurfParamType,
) -> Result<()> {
    let handles: Vec<O> = loops.iter().map(|&l| O::from_loop(l)).collect();
    let (raw, done) = match class.get_loop_crossings(k, geometry, &handles, Some(props)) {
        Ok(c) => (c.raw_touches, c.done_touches),
        Err(e) if must_propagate(&e) => return Err(e),
        Err(_) => (Vec::new(), Vec::new()),
    };
    if dir == SurfParamType::U {
        props.raw_touch_list_u = raw;
        props.done_touch_list_u = done;
    } else {
        props.raw_touch_list_v = raw;
        props.done_touch_list_v = done;
    }
    Ok(())
}

/// The seam classification of one direction: the seam curve classified against the
/// face, the touch lists filled, false seam edge end classifications cleared;
/// `(classification, crossed, missing, near_miss, curves, boundary_touches)`.
#[allow(clippy::too_many_arguments)]
fn classify_seam<O: LoopObject + 'static, M: CurveOnClassifyBrep<O>>(
    k: &Kernel,
    f: FaceId,
    objects: &mut M,
    dir: SurfParamType,
    periodic: bool,
    surface_zone_tol_3d: f64,
    outer_loop_only: bool,
    loops: &[LoopId],
    props: &mut FaceProps<O>,
    touches_read: bool,
) -> Result<(CurveClassification<O>, bool, bool, bool, SeamCurves, bool)> {
    profile_scope!(k, "topology::face::classify_seam");
    // Build SeamConst curve, and its ruling on a cone (`Surface::seam_ruling`)
    let surface = objects
        .classify_surface(f)?
        .ok_or_else(|| null("HasSeamProblem: face without surface"))?;
    let seam = surface
        .create_seam_curve(k, dir, periodic)?
        .ok_or_else(|| null("HasSeamProblem: periodic surface without seam curve"))?;
    let ruling = surface.seam_ruling(k, dir, &seam)?;
    let seam_uv = seam.uv_curve().clone();
    let interval = seam.natural_interval();
    let seam = Curve::from(seam);
    let temp = |i: usize| -> Result<O> {
        O::temporary(i, ClassObjectKind::Curve).ok_or_else(|| {
            null("HasSeamProblem: classification handles cannot name the seam curve")
        })
    };
    let (ci, ui) = if dir == SurfParamType::V {
        SEAM_V_TEMPS
    } else {
        SEAM_U_TEMPS
    };
    let (seam_h, seam_uv_h) = (temp(ci)?, temp(ui)?);
    let mut objects = WithSeam {
        inner: objects,
        seam: Some((seam_h, &seam)),
        seam_uv: Some((seam_uv_h, &seam_uv)),
        seam_ruling: ruling.as_ref(),
    };

    // build Seam classification object (owning the curve, edge not modified)
    let mut class =
        CurveClassification::with_curve_interval(k, seam_h, interval, surface_zone_tol_3d);
    class.set_uv_curve1(Some(seam_uv_h));
    class.set_surface1(objects.face_surface(f));
    class.set_is_curve_owned(true);

    // inform the public - DoingSeams - user requested OuterSeamOnly value
    class.set_tgt_loops_only(outer_loop_only);
    class.set_ok_to_set_tolerance(false);
    // not upstream: the seam curve itself is checked against the face's edges within both
    // tolerances, as upstream does (docs/booleans.md, "Seams and poles")
    class.set_source_reach(crate::intersect::curve_class::p1::SourceReach::Boundary);

    // classify the SeamCurve3d against this face (status ignored)
    match curve_on_classify_mut(k, f, &mut objects, false, &mut class, true, false, false) {
        Err(e) if must_propagate(&e) => return Err(e),
        _ => {}
    }

    // How many times is the Seam crossed by loop (the touch lists, for a reader of them:
    // `has_seam_problem_mut`'s `touches_read`)
    if touches_read {
        profile_scope!(k, "topology::face::seam_loop_crossings");
        get_loop_crossings(k, &objects, &class, loops, props, dir)?;
    }

    let mut boundary = None;
    let mut checked = Vec::new();
    let mut excludes = |edge| -> Result<bool> {
        if let Some((_, excluded)) = checked.iter().find(|(e, _)| *e == edge) {
            return Ok(*excluded);
        }
        // Build the geometric certificate only when an edge witness needs it.
        // The outer option also remembers an unsupported surface's None result.
        if boundary.is_none() {
            boundary = Some(seam_boundary(k, f, dir, &objects)?);
        }
        let excluded = match boundary.as_ref().and_then(Option::as_ref) {
            Some(boundary) => boundary.excludes(k, f, &objects, edge)?,
            None => false,
        };
        checked.push((edge, excluded));
        Ok(excluded)
    };
    let raw_touches = if dir == SurfParamType::U {
        &props.raw_touch_list_u
    } else {
        &props.raw_touch_list_v
    };
    // Review can clear endpoint classifications. Read each raw touch's original
    // edge witness first, using the same verdict as the crossing check below.
    let touches_boundary = touches_seam_boundary(&objects, &class, raw_touches, &mut excludes)?;

    // Find and Fix False SeamEdge EndPoint Classifications (status ignored)
    match review_start_and_stop_on_seam_crv_classifies(k, &objects, &mut class) {
        Err(e) if must_propagate(&e) => return Err(e),
        _ => {}
    }

    // analyze the classification for problems (Crossing or Missing)
    let crossed = class.is_crossed_by_edge_unless(&objects, &mut excludes)?;
    let missing = class.is_crossing_face(Some(objects.face(f))); // segments in Face but not on an Edge
    let near_miss = class.has_near_misses(k, &objects, false)?;
    let curves = SeamCurves {
        curve: seam,
        uv_curve: seam_uv,
    };
    Ok((class, crossed, missing, near_miss, curves, touches_boundary))
}

/// The two parameter-domain sides representing one periodic seam.
pub struct SeamBoundary {
    pub lines: [Curve; 2],
    pub fixed: [f64; 2],
    pub direction: SurfParamType,
    pub span: (f64, f64),
}

impl SeamBoundary {
    /// A represented seam is not a crossing of the material boundary. Otherwise,
    /// every edge-use trim on this face must be proved clear of both seam sides.
    fn excludes<O: LoopObject + 'static, M: CurveOnClassifyBrep<O>>(
        &self,
        k: &Kernel,
        f: FaceId,
        objects: &M,
        edge: Option<O>,
    ) -> Result<bool> {
        let Some((b, EntityRef::Edge(e))) = edge.and_then(|e| objects.topology_entity(e)) else {
            return Ok(false);
        };
        let represented_seam = edge::face_on_both_sides(b, e, f)?;
        let interval = b.edge(e)?.interval;
        let (mut all_seam, mut all_disjoint) = (represented_seam, true);
        let mut saw_use = false;
        for &eu in &b.edge(e)?.edgeuses {
            if eu1::face(b, eu)? != Some(f) {
                continue;
            }
            let (Some(trim), Some(holder)) = eu1::uv_trim_curve(b, eu)? else {
                return Ok(false);
            };
            // A mate shares a trim only when it belongs to this same face.
            if eu1::face(b, holder)? != Some(f) {
                return Ok(false);
            }
            saw_use = true;
            let on_seam = self
                .fixed
                .iter()
                .any(|&fixed| trim_on_seam(trim, self.direction, fixed));
            all_seam &= on_seam;
            if all_disjoint {
                all_disjoint = !on_seam && self.separates_trim(k, trim, interval)?;
            }
            if !all_seam && !all_disjoint {
                return Ok(false);
            }
        }
        Ok(saw_use && (all_seam || all_disjoint))
    }

    pub fn separates_trim(&self, k: &Kernel, trim: &Curve, interval: Extent1d) -> Result<bool> {
        let Some(trim) = uv_trim_in_xy(trim)? else {
            return Ok(false);
        };
        let Some(points) = trim.piece_hull_points(&interval) else {
            return Ok(false);
        };
        // Both finite seam segments must cover the entire varying coordinate.
        // Their endpoint enclosures give an inward bound on that covered span.
        let within = !points.is_empty()
            && points.iter().all(|&(p, error)| {
                let value = varying_coordinate(p, self.direction);
                value.is_finite()
                    && error.is_finite()
                    && error >= 0.0
                    && crate::geom::certified::next_down(value - error) >= self.span.0
                    && crate::geom::certified::next_up(value + error) <= self.span.1
            });
        if !within {
            return Ok(false);
        }
        for line in &self.lines {
            if !line.proved_disjoint(k, line.natural_interval(), &trim, interval)? {
                return Ok(false);
            }
        }
        Ok(true)
    }
}

/// Exact parameter-domain seam geometry. Unsupported definitions provide no
/// exclusion certificate; the existing crossing classification is retained.
fn seam_boundary<O: LoopObject + 'static, M: CurveOnClassifyBrep<O>>(
    k: &Kernel,
    f: FaceId,
    direction: SurfParamType,
    objects: &M,
) -> Result<Option<SeamBoundary>> {
    let Some(surface) = objects.classify_surface(f)? else {
        return Ok(None);
    };
    if surface.procedural_definition().is_some() {
        return Ok(None);
    }
    let Some(native) = crate::surface::surface::exact_pieces::exact_nurbs_surface(k, surface)?
    else {
        return Ok(None);
    };
    if native.is_out_of_bounds_enabled() {
        return Ok(None);
    }
    let Some(net) = native.gw_nurb() else {
        return Ok(None);
    };
    let (p, q) = net.degrees();
    if !(crate::nurbs::nurbs_crv::is_clamped(net.u_knots(), p)
        && crate::nurbs::nurbs_crv::is_clamped(net.v_knots(), q))
    {
        return Ok(None);
    }
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let native_domain = native.natural_uv_domain();
    if domain.min() != native_domain.min() || domain.max() != native_domain.max() {
        return Ok(None);
    }
    let (lo, hi) = (domain.min(), domain.max());
    let span_lo = lo.x.min(lo.y) - (hi.x - lo.x);
    let span_hi = hi.x.max(hi.y) + (hi.y - lo.y);
    if !(span_lo.is_finite() && span_hi.is_finite()) {
        return Ok(None);
    }
    let fixed = if direction == SurfParamType::U {
        [lo.x, hi.x]
    } else {
        [lo.y, hi.y]
    };
    let lines = fixed.map(|value| {
        let (a, b) = if direction == SurfParamType::U {
            (
                Point3::new(value, span_lo, 0.0),
                Point3::new(value, span_hi, 0.0),
            )
        } else {
            (
                Point3::new(span_lo, value, 0.0),
                Point3::new(span_hi, value, 0.0),
            )
        };
        Curve::from(crate::curve::line::Line::from_points(a, b, 3))
    });
    let Some(span) = covered_seam_span(&lines, direction) else {
        return Ok(None);
    };
    Ok(Some(SeamBoundary {
        lines,
        fixed,
        direction,
        span,
    }))
}

/// Raw coincident touches survive touch-list processing. Apply the same edge
/// certificate here before requesting relocation of a missing periodic seam.
pub fn touches_seam_boundary<O: LoopObject + 'static, M: FaceBrep>(
    objects: &M,
    class: &CurveClassification<O>,
    touches: &[crate::intersect::curve_class::p1::TouchData<O>],
    excludes: &mut impl FnMut(Option<O>) -> Result<bool>,
) -> Result<bool> {
    for touch in touches {
        let Some(o) = touch.connected_to else {
            continue;
        };
        let l = o
            .as_loop()
            .ok_or_else(|| null("HasSeamProblem: touch not connected to a loop"))?;
        let lu = objects
            .brep()
            .loop_(l)?
            .loopuse
            .ok_or_else(|| null("HasSeamProblem: loop without loop use"))?;
        if loopuse::is_vertex_loopuse(objects.brep(), lu)? {
            continue;
        }
        let point = usize::try_from(touch.pt_classify_index)
            .ok()
            .and_then(|index| {
                if index == 0 {
                    class.intervals().first().map(|i| &i.start)
                } else {
                    class.intervals().get(index - 1).map(|i| &i.end)
                }
            });
        let excluded = match point.and_then(PointClassification::edge_object) {
            Some(edge) => excludes(Some(edge))?,
            None => false,
        };
        if !excluded {
            return Ok(true);
        }
    }
    Ok(false)
}

/// `HasSeamProblem`: whether the seams of the face's periodic surface are badly
/// represented: crossed by face edges without a vertex there, or not represented by
/// seam edges (allowing for edge/face gaps beyond tolerance). Each periodic direction's
/// seam curve is classified against the face (`class_u`, `class_v`). A whole closed
/// surface with only vertex loops has the unclassified parts of its seams in the face
/// (missing). On a doubly periodic surface a seam that does not meet any loop is missing
/// when the other seam starts in or enters the face (the torus case; crossed only when
/// that other seam touches an edge loop), and both are missing when neither meets a loop
/// and every closed edge loop runs clockwise in 3D. Without stage 2 face properties
/// (`opts.face_props` below `PropStage::Stage2A`), `SetProps_Stage2` runs instead
/// (which calls back here) and its results are returned with `has_problem` `true` (the
/// `SM_SUCCESS`, `1000`, upstream returns as `SmBoolean`).
///
/// `objects` names the face's topology and geometry in the classifications, as for
/// [`crate::query::face::p2::curve_on_classify`]; the seam curves are its temporaries 0 and 1
/// ([`ClassObject::temporary`]).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for
/// handles that cannot name temporaries, a periodic surface without seam curve and for
/// stage 2 properties without seam classifications (upstream dereferences them); those
/// of the periodicity tests, [`FaceProps::set_props_stage2`], the classification
/// predicates; [`SolidError::Unported`] (module docs).
#[allow(clippy::too_many_lines)]
pub fn has_seam_problem<O: LoopObject + 'static, M: CurveOnClassifyObjects<O>>(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    objects: &M,
    opts: HasSeamProblemOptions<'_, O>,
) -> Result<SeamCheck<O>> {
    has_seam_problem_cached(k, b, f, objects, opts, &mut CurveOnClassifyCache::default())
}

/// Seam checking on the private copy of `b` that `cache` holds (the temporary
/// classification-copy deviation of `query::face::p2`). Sharing it across U and V
/// preserves lazy gap writes and sibling invalidations in native query order.
fn has_seam_problem_cached<O: LoopObject + 'static, M: CurveOnClassifyObjects<O>>(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    objects: &M,
    opts: HasSeamProblemOptions<'_, O>,
    cache: &mut CurveOnClassifyCache,
) -> Result<SeamCheck<O>> {
    has_seam_problem_mut(
        k,
        f,
        &mut SnapshotObjects::new(objects, b, cache.snapshot(b)),
        opts,
    )
}

/// [`has_seam_problem`] on the face's own B-rep (`objects`' [`FaceBrep::brep`]): what
/// the seam classifications and the `SetProps_Stage2` they may run leave on the B-rep
/// (UV trim curves, the trimmed cache's tolerance growth, gap caches) stays there, made
/// in upstream's order, and the V seam reads the B-rep as the U seam left it.
///
/// # Errors
///
/// As [`has_seam_problem`].
#[allow(clippy::too_many_lines)]
pub fn has_seam_problem_mut<O: LoopObject + 'static, M: CurveOnClassifyBrep<O>>(
    k: &Kernel,
    f: FaceId,
    objects: &mut M,
    opts: HasSeamProblemOptions<'_, O>,
) -> Result<SeamCheck<O>> {
    let HasSeamProblemOptions {
        outer_loop_only,
        periodic_u: opt_periodic_u,
        periodic_v: opt_periodic_v,
        face_props,
    } = opts;

    // Init outputs
    let mut out = SeamCheck {
        has_problem: false,
        class_u: CurveClassification::new(k),
        class_v: CurveClassification::new(k),
        problem: SeamProblem {
            crossed: SurfParamType::Unknown,
            missing: SurfParamType::Unknown,
            near_miss: SurfParamType::Unknown,
        },
        seam_u: None,
        seam_v: None,
    };

    // Use the face's actual surface, as upstream does. A geometry copy drops its
    // owner and would make surface_zone_tol_3d use the system tolerance instead.
    // no work - no surface - return Okay
    let Some(surface) = objects.classify_surface(f)? else {
        return Ok(out);
    };

    // classify periodic surface and prepare for upcoming classifications
    let uv_domain = surface.natural_uv_domain_with_nurb(k)?;
    let closed_c1 = |closed: Tri, val: ContinuityType| {
        closed != Tri::False && val as i32 >= ContinuityType::C1 as i32
    };
    let periodic_u = match (opt_periodic_u, face_props.as_deref()) {
        (Some(p), _) => p,
        (None, Some(fp)) => closed_c1(fp.closed_u, fp.closed_val_u),
        (None, None) => surface.is_periodic(k, &uv_domain, SurfParamType::U)?,
    };
    let periodic_v = match (opt_periodic_v, face_props.as_deref()) {
        (Some(p), _) => p,
        (None, Some(fp)) => closed_c1(fp.closed_v, fp.closed_val_v),
        (None, None) => surface.is_periodic(k, &uv_domain, SurfParamType::V)?,
    };

    // low work - Face->Surface is not periodic - return Okay
    if !periodic_u && !periodic_v {
        out.problem = SeamProblem {
            crossed: SurfParamType::Neither,
            missing: SurfParamType::Neither,
            near_miss: SurfParamType::Neither,
        };
        return Ok(out);
    }

    // locals
    let surface_zone_tol_3d = surface_zone_tol_3d(k, objects.brep(), f, surface)?;
    let mut crossed_u = false;
    let mut crossed_v = false;
    let mut boundary_touches_u = false;
    let mut boundary_touches_v = false;
    let mut missing_u = false;
    let mut missing_v = false;
    let mut near_miss_u = false;
    let mut near_miss_v = false;
    let loops = super::p2::loops(objects.brep(), f, false, None)?;

    // make sure there is a FaceProps that's at least running SmFaceProps::SetProps_Stage2
    let mut local_props;
    let props: &mut FaceProps<O> = if let Some(p) = face_props {
        p
    } else {
        local_props = FaceProps::new();
        // made for this call and dropped after it: nothing reads its touch lists past
        // this call's own doubly periodic cases (`touches_read` below)
        local_props.touch_lists_read = false;
        &mut local_props
    };
    if props.prop_stage < PropStage::Stage2A {
        // run FaceProps->SetProps_Stage2: This is a recursive call after which
        // HasSeamProblem has already run
        let index = if props.face_index == crate::heal::face_props::UNDEF_ULONG {
            0
        } else {
            props.face_index
        };
        props.set_props_stage2_with(
            k,
            objects,
            f,
            index,
            HealerOpType::All,
            &mut |k, objects, f, cu, cv, p| {
                // HasSeamProblem(*m_pCrvClassU, *m_pCrvClassV, .., FALSE, &m_bClosedU,
                // &m_bClosedV, this): an UNSURE closed flag reads as TRUE
                let (closed_u, closed_v) = (p.closed_u != Tri::False, p.closed_v != Tri::False);
                let check = has_seam_problem_mut(
                    k,
                    f,
                    objects,
                    HasSeamProblemOptions {
                        outer_loop_only: false,
                        periodic_u: Some(closed_u),
                        periodic_v: Some(closed_v),
                        face_props: Some(p),
                    },
                )?;
                *cu = check.class_u;
                *cv = check.class_v;
                Ok(crate::heal::face_props::SeamProblem {
                    crossed: check.problem.crossed,
                    missing: check.problem.missing,
                    near_miss: check.problem.near_miss,
                })
            },
        )?;

        // set output and return
        out.class_u = props
            .crv_class_u
            .clone()
            .ok_or_else(|| null("HasSeamProblem: face properties without U seam classification"))?;
        out.class_v = props
            .crv_class_v
            .clone()
            .ok_or_else(|| null("HasSeamProblem: face properties without V seam classification"))?;
        out.problem = SeamProblem {
            crossed: props.bad_crossed_seam_dir,
            missing: props.bad_missing_seam_dir,
            near_miss: props.bad_near_miss_seam_dir,
        };

        // all done: upstream returns SM_SUCCESS (1000) as the SmBoolean result
        out.has_problem = true;
        return Ok(out);
    }

    // arrive here when HasSeamProblems() is called from SetProps_Stage2

    // Not upstream: the seams' touch lists are read by the doubly periodic cases below and
    // by the properties' later stages (`LoopProps::set_props`, stage 3's loop
    // classification). Properties made for this call alone reach neither, unless the
    // surface is doubly periodic by the flags used below.
    // (a shortcut that never changes a result: with `Kernel::memoize_curve_caches` off the
    // lists are collected anyway, to check that)
    let touches_read =
        !k.memoize_curve_caches || props.touch_lists_read || (periodic_u && periodic_v);

    // periodic in U
    if periodic_u {
        let (class, crossed, missing, near_miss, curves, boundary_touches) = classify_seam(
            k,
            f,
            objects,
            SurfParamType::U,
            periodic_u,
            surface_zone_tol_3d,
            outer_loop_only,
            &loops,
            props,
            touches_read,
        )?;
        out.class_u = class;
        out.seam_u = Some(curves);
        boundary_touches_u = boundary_touches;
        (crossed_u, missing_u, near_miss_u) = (crossed, missing, near_miss);
    }

    // periodic in V
    if periodic_v {
        let (class, crossed, missing, near_miss, curves, boundary_touches) = classify_seam(
            k,
            f,
            objects,
            SurfParamType::V,
            periodic_v,
            surface_zone_tol_3d,
            outer_loop_only,
            &loops,
            props,
            touches_read,
        )?;
        out.class_v = class;
        out.seam_v = Some(curves);
        boundary_touches_v = boundary_touches;
        (crossed_v, missing_v, near_miss_v) = (crossed, missing, near_miss);
    }

    // With only isolated vertex loops, the whole closed surface is retained. Fill the
    // unknown portions of each seam, keeping existing vertex hits so insertion connects
    // to the original graph, including shared vertices.
    if super::p3::is_closed_surface_with_vertex_loops(k, objects.brep(), f, Some(&*props))? {
        let this = objects.face(f);
        let seams = [
            (&mut out.class_u, periodic_u),
            (&mut out.class_v, periodic_v),
        ];
        for (class, periodic) in seams {
            if !periodic {
                continue;
            }
            for interval in 0..class.size() {
                let ivl = class.at_mut(interval)?;
                for point in [&mut ivl.start, &mut ivl.mid, &mut ivl.end] {
                    if point.point_class() == PointClassType::Unknown {
                        point.set_class_object(PointClassType::Face, Some(this));
                    }
                }
            }
        }
        missing_u = periodic_u && out.class_u.is_crossing_face(Some(this));
        missing_v = periodic_v && out.class_v.is_crossing_face(Some(this));
    }

    // remember when SeamCrvU / SeamCrvV has no FaceLoop Bndry XSects
    let no_xsect_seam_u = no_xsect(&out.class_u)?;
    let no_xsect_seam_v = no_xsect(&out.class_v)?;

    // If Surface is doubly periodic, handle special torus case: an entire
    // NonIntersecting Seam may be Missing
    if periodic_u && periodic_v {
        let this = objects.face(f);

        // Both seam curves start at (Umin,Vmin). If a nonintersecting seam has this point
        // inside the face, its entire curve is inside. Coincident IN/ON/IN touches can
        // disappear from the processed crossing list.
        let starts_in_face = |class: &CurveClassification<O>| -> Result<bool> {
            Ok(class.size() > 0 && {
                let start = &class.at(0)?.start;
                start.point_class() == PointClassType::Face && start.object() == Some(this)
            })
        };
        let v_start_in_face = starts_in_face(&out.class_v)?;
        let u_start_in_face = starts_in_face(&out.class_u)?;

        // Raw coincident touches remain visible, but their edge witnesses have
        // already received the same geometric verdict as the crossing candidates.
        // use the shared seam point or crossing list to detect a missing SeamU
        if no_xsect_seam_u
            && (v_start_in_face
                || props
                    .done_touch_list_v
                    .first()
                    .is_some_and(|t| t.loop_dir == CrvDirOnFaceType::In))
        {
            missing_u = true;
            mark_in_face(&mut out.class_u, this)?;

            // A boundary crossing can require relocating either seam. Isolated vertex
            // loops only require insertion through their existing vertices.
            if boundary_touches_v {
                crossed_u = true;
                crossed_v = true;
            }
        }

        // use the shared seam point or crossing list to detect a missing SeamV
        if no_xsect_seam_v
            && (u_start_in_face
                || props
                    .done_touch_list_u
                    .first()
                    .is_some_and(|t| t.loop_dir == CrvDirOnFaceType::In))
        {
            missing_v = true;
            mark_in_face(&mut out.class_v, this)?;

            // A boundary crossing can require relocating either seam. Isolated vertex
            // loops only require insertion through their existing vertices.
            if boundary_touches_u {
                crossed_u = true;
                crossed_v = true;
            }
        }
    }

    // If neither seam intersects a boundary on a doubly periodic surface, all closed
    // clockwise area loops describe holes in the retained face. Use the defining curves,
    // not stored loop labels or optional UV trims. Stage 3 loop containment is not
    // available while these Stage 2 properties are built.
    if periodic_u && periodic_v && no_xsect_seam_u && no_xsect_seam_v && !loops.is_empty() {
        let mut all_clockwise = true;
        for &l in &loops {
            // Isolated vertices do not enclose a retained patch. They have no measured
            // loop orientation and cannot disprove missing seams.
            let lu = objects
                .brep()
                .loop_(l)?
                .loopuse
                .ok_or_else(|| null("HasSeamProblem: loop without loop use"))?;
            if loopuse::is_vertex_loopuse(objects.brep(), lu)? {
                continue;
            }
            if !loopuse::is_closed_ptrs(objects.brep(), lu)? {
                all_clockwise = false;
                break;
            }
            // (a failing status is not clockwise)
            let orient = match super::p3::compute_loop_orientation_3d(k, objects.brep(), f, l, None)
            {
                Ok(o) => o,
                Err(e) if must_propagate(&e) => return Err(e),
                Err(_) => OrientType::Unknown,
            };
            if orient != OrientType::Opposite {
                all_clockwise = false;
                break;
            }
        }
        if all_clockwise {
            missing_u = true;
            missing_v = true;
            let this = objects.face(f);
            mark_in_face(&mut out.class_u, this)?;
            mark_in_face(&mut out.class_v, this)?;
        }
    }

    // Other nonintersecting cases remain unresolved. In particular, stored loop
    // order/orientation cannot replace geometric evidence for singly periodic surfaces
    // or ambiguous, degenerate, and mixed-orientation loops.

    out.problem = SeamProblem {
        crossed: sp_of(crossed_u, crossed_v),
        missing: sp_of(missing_u, missing_v),
        near_miss: sp_of(near_miss_u, near_miss_v),
    };
    out.has_problem = crossed_u || crossed_v || missing_u || missing_v;
    Ok(out)
}

/// The classification objects of face `f`'s own B-rep for a [`has_seam_problem`] caller
/// that holds [`LoopObject`] handles only (`SmFaceProps::SetProps_Stage2`, the seam
/// checks of `SmFace::MoveSeam` / `SmFace::SplitAtSeam`): upstream's `SmObject` pointers
/// name the B-rep's own entities and geometry. The face, its surface, the B-rep
/// topology, edge curves and UV trim curves are the handles [`LoopObject::from_face`],
/// [`LoopObject::from_face_surface`], [`LoopObject::from_topology`],
/// [`LoopObject::from_edge_curve`] and [`LoopObject::from_trim_curve`] name (and their
/// inverses resolve); the seam curves are the handle type's temporaries
/// ([`ClassObject::temporary`]). Tolerances, points and vertex/face gaps are those
/// stored in `b` (a gap is computed on a snapshot, as `GetVertexFaceGap` fills a lazy
/// cache).
///
/// Over `&mut Brep` the objects are also the [`MergeIntervalBrep`] of
/// `SmFace::SplitAtSeam`'s `MergeIntervals` ([`BrepSeamObjects::for_merge`]): the
/// merge edits the face's own B-rep, with its notifications kept in the objects' own
/// (otherwise empty) records and attribute store.
#[derive(Debug)]
pub struct BrepSeamObjects<'b, O, B = &'b Brep> {
    /// The kernel of the vertex/face gap computation; `None` for the merge objects,
    /// whose merge holds the kernel mutably (a gap is then the vertex use's cached one).
    k: Option<&'b Kernel>,
    b: B,
    f: FaceId,
    face: O,
    surface: Option<O>,
    /// The notification records of the merge's edits (see [`MergeIntervalBrep`]).
    records: crate::topology::topology::NotifyRecords,
    /// The attribute store of the merge's edits.
    attributes: AttributeStore,
    /// The caller's notification environment of the merge's edits (its records,
    /// attributes, context callbacks and identities), when the caller tracks them
    /// ([`BrepSeamObjects::for_merge_notified`]); `None` keeps them in
    /// [`Self::records`] / [`Self::attributes`] without context callbacks.
    notify: Option<edge::NotifyEnv<'b>>,
}

impl<'b, O: LoopObject + 'static, B: FaceBrep> BrepSeamObjects<'b, O, B> {
    /// The objects of face `f` of `b`.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling face; [`SolidError::InvalidInput`] when
    /// `O` cannot name the face, its surface, the B-rep topology, edge curves, trim
    /// curves or the seam temporaries (a limitation of the handle type, not an upstream
    /// status).
    pub fn new(k: &'b Kernel, b: B, f: FaceId) -> Result<Self> {
        Self::build(Some(k), b, f)
    }

    /// [`Self::new`] with an optional gap kernel.
    fn build(k: Option<&'b Kernel>, b: B, f: FaceId) -> Result<Self> {
        let no = || {
            SolidError::invalid_input(
                OP_SEAM_OBJECTS,
                "classification handles cannot name the face's topology, curves or seam curves",
            )
        };
        // a handle type names every entity of a kind or none (LoopObject), so the first
        // ids answer for all
        let e0 = EdgeId::from_index(0);
        let eu0 = EdgeuseId::from_index(0);
        let names_all = O::from_topology(EntityRef::Vertex(VertexId::from_index(0))).is_some()
            && O::from_topology(EntityRef::Edge(e0)).is_some()
            && O::from_topology(EntityRef::Vertexuse(VertexuseId::from_index(0))).is_some()
            && O::from_topology(EntityRef::Edgeuse(eu0)).is_some()
            && O::from_edge_curve(e0).is_some()
            && O::from_trim_curve(eu0).is_some()
            && [
                SEAM_U_TEMPS.0,
                SEAM_U_TEMPS.1,
                SEAM_V_TEMPS.0,
                SEAM_V_TEMPS.1,
            ]
            .iter()
            .all(|&i| O::temporary(i, ClassObjectKind::Curve).is_some());
        if !names_all {
            return Err(no());
        }
        let surface = if b.brep().face(f)?.surface.is_some() {
            Some(O::from_face_surface(f).ok_or_else(no)?)
        } else {
            None
        };
        Ok(Self {
            k,
            b,
            f,
            face: O::from_face(f).ok_or_else(no)?,
            surface,
            records: crate::topology::topology::NotifyRecords::new(),
            attributes: AttributeStore::default(),
            notify: None,
        })
    }

    /// The B-rep entity `o` names (the face handle included).
    pub(crate) fn entity(&self, o: O) -> Option<EntityRef> {
        if o == self.face {
            return Some(EntityRef::Face(self.f));
        }
        o.as_topology()
    }

    /// The handle of B-rep entity `t` ([`Self::new`] checked that `O` names topology, so
    /// the face handle fallback is never taken).
    fn topology(&self, t: EntityRef) -> O {
        match t {
            EntityRef::Face(f) if f == self.f => self.face,
            _ => O::from_topology(t).unwrap_or(self.face),
        }
    }
}

impl<O: LoopObject + 'static, B: FaceBrep> ClassGeometry<O> for BrepSeamObjects<'_, O, B> {
    fn curve(&self, o: O) -> Option<&Curve> {
        if let Some(e) = o.as_edge_curve() {
            return self.b.brep().edge(e).ok()?.curve.as_ref();
        }
        if let Some(eu) = o.as_trim_curve() {
            return eu1::uv_trim_curve(self.b.brep(), eu).ok()?.0;
        }
        None
    }

    fn surface(&self, o: O) -> Option<&Surface> {
        if self.surface == Some(o) {
            return self.b.brep().face(self.f).ok()?.surface.as_ref();
        }
        None
    }

    fn volume(&self, _o: O) -> Option<&Volume> {
        None
    }

    fn point(&self, o: O) -> Option<Point3> {
        self.classification_vertex_point(o)
    }

    fn classification_vertex_point(&self, vertex: O) -> Option<Point3> {
        match self.entity(vertex)? {
            EntityRef::Vertex(v) => self.b.brep().vertex(v).ok().map(|v| v.point),
            _ => None,
        }
    }

    fn topology_zone_tol_3d(&self, object: O) -> Option<f64> {
        match self.entity(object)? {
            EntityRef::Vertex(v) => self.b.brep().vertex(v).ok().map(|v| v.tolerance),
            EntityRef::Edge(e) => self.b.brep().edge(e).ok().map(|e| e.tolerance),
            EntityRef::Face(f) => self.b.brep().face(f).ok().map(|f| f.tolerance),
            _ => None,
        }
    }

    fn vertex_face_gap(&self, vertex: O, surface: &Surface, face: Option<O>) -> Option<f64> {
        let EntityRef::Vertex(v) = self.entity(vertex)? else {
            return None;
        };
        let f = match face {
            Some(h) => match self.entity(h)? {
                EntityRef::Face(f) => f,
                _ => return None,
            },
            // the face whose surface `surface` is (`SmSurface::GetFace`)
            None => self
                .b
                .brep()
                .faces()
                .iter()
                .find(|(_, r)| r.surface.as_ref().is_some_and(|s| std::ptr::eq(core::ptr::from_ref(s), core::ptr::from_ref(surface))))
                .map(|(f, _)| f)?,
        };
        let vu = vertex::vertexuse_of_face(self.b.brep(), v, Some(f)).ok()??;
        let Some(k) = self.k else {
            // the merge objects: the vertex use's gap when there is none or it is
            // cached; an uncached gap is unresolved (the merge holds the kernel)
            if !vertexuse::has_vertex_face_gap(self.b.brep(), vu).ok()? {
                return Some(0.0);
            }
            let gap = self.b.brep().vertexuse(vu).ok()?.vertex_face_gap;
            return gap.is_init().then_some(gap.gap_3d);
        };
        let mut snapshot = self.b.brep().clone_sharing_surface_caches();
        let gap = vertexuse::vertex_face_gap(k, &mut snapshot, vu, false).ok()?;
        Some(gap.map_or(0.0, |g| g.gap_3d))
    }

    fn topology_entity(&self, object: O) -> Option<(&Brep, EntityRef)> {
        Some((self.b.brep(), self.entity(object)?))
    }

    fn topology_handle(&self, entity: EntityRef) -> Option<O> {
        Some(self.topology(entity))
    }
}

impl<O: LoopObject + 'static, B: FaceBrep> CurveOnClassifyObjects<O> for BrepSeamObjects<'_, O, B> {
    fn face(&self, f: FaceId) -> O {
        self.topology(EntityRef::Face(f))
    }

    fn vertex(&self, v: VertexId) -> O {
        self.topology(EntityRef::Vertex(v))
    }

    fn edge(&self, e: EdgeId) -> O {
        self.topology(EntityRef::Edge(e))
    }

    fn vertexuse(&self, vu: VertexuseId) -> O {
        self.topology(EntityRef::Vertexuse(vu))
    }

    fn edgeuse(&self, eu: EdgeuseId) -> O {
        self.topology(EntityRef::Edgeuse(eu))
    }

    fn edge_curve(&self, e: EdgeId) -> O {
        O::from_edge_curve(e).unwrap_or(self.face)
    }

    fn trim_curve(&self, eu: EdgeuseId) -> O {
        O::from_trim_curve(eu).unwrap_or(self.face)
    }

    fn face_surface(&self, f: FaceId) -> Option<O> {
        if f == self.f {
            self.surface
        } else {
            None
        }
    }

    fn loop_id(&self, tgt_loop: O) -> Option<LoopId> {
        tgt_loop.as_loop()
    }
}

/// `pFace->HasSeamProblem(..)` for a caller holding [`LoopObject`] handles only:
/// [`has_seam_problem`] with the face's own B-rep objects ([`BrepSeamObjects`]).
///
/// # Errors
///
/// Those of [`BrepSeamObjects::new`] and [`has_seam_problem`].
pub fn has_seam_problem_in_brep<O: LoopObject + 'static>(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    opts: HasSeamProblemOptions<'_, O>,
) -> Result<SeamCheck<O>> {
    has_seam_problem_in_brep_cached(k, b, f, opts, &mut CurveOnClassifyCache::default())
}

impl<O: LoopObject + 'static> ClassGeometryMut<O> for BrepSeamObjects<'_, O, &mut Brep> {
    fn curve_mut(&mut self, o: O) -> Option<&mut Curve> {
        match o.as_edge_curve() {
            Some(e) => self.b.edge_mut(e).ok()?.curve.as_mut(),
            None => None,
        }
    }
    fn topology_entity_mut(&mut self, o: O) -> Option<(&mut Brep, EntityRef)> {
        let e = self.entity(o)?;
        Some((&mut *self.b, e))
    }
}

impl<'b, O: LoopObject + 'static> BrepSeamObjects<'b, O, &'b mut Brep> {
    /// The objects of face `f` of `b` for `SmFace::SplitAtSeam`'s `MergeIntervals`
    /// ([`CurveClassification::merge_intervals_mut`]), which holds the kernel
    /// mutably: a vertex/face gap is the vertex use's cached one.
    ///
    /// # Errors
    ///
    /// As [`BrepSeamObjects::new`].
    pub fn for_merge(b: &'b mut Brep, f: FaceId) -> Result<Self> {
        Self::build(None, b, f)
    }

    /// [`Self::for_merge`] notifying the merge's edits through `notify` (upstream's
    /// `SmObject::Notify` reaches the context's system callback, e.g. a healer's
    /// `SmTrackTopologyChanges`), under `notify`'s identities.
    ///
    /// # Errors
    ///
    /// As [`BrepSeamObjects::new`].
    pub fn for_merge_notified(
        b: &'b mut Brep,
        f: FaceId,
        notify: edge::NotifyEnv<'b>,
    ) -> Result<Self> {
        let mut objects = Self::build(None, b, f)?;
        objects.notify = Some(notify);
        Ok(objects)
    }
}

/// The face's own B-rep for every topology handle: `MergeIntervals` edits the
/// entities upstream's `SmObject` pointers name. Its notifications go to the objects'
/// own records under `loopuse::notify_ref` identities (the B-rep carries no
/// attribute store or context callbacks), with a split edge's new curve named the
/// same way.
impl<O: LoopObject + 'static> MergeIntervalBrep<O> for BrepSeamObjects<'_, O, &mut Brep> {
    fn growth_is_bounded(&self) -> bool {
        // the seam merge copies the seam the body already carries; on imported data the gap
        // is the data's own error, and growth is upstream's (§8, imported data)
        false
    }
    fn merge_context(&mut self, o: O) -> Option<MergeContext<'_, O>> {
        let target = self.entity(o)?;
        if !matches!(
            target,
            EntityRef::Vertex(_) | EntityRef::Edge(_) | EntityRef::Face(_) | EntityRef::Region(_)
        ) {
            return None;
        }
        let (f, face) = (self.f, self.face);
        Some(MergeContext {
            brep: &mut *self.b,
            target,
            handle: Box::new(move |e| match e {
                EntityRef::Face(x) if x == f => face,
                _ => O::from_topology(e).unwrap_or(face),
            }),
            notifications: match self.notify.as_mut() {
                Some(n) => edge::NotifyEnv {
                    records: &mut *n.records,
                    attributes: &mut *n.attributes,
                    context: n.context.as_deref_mut(),
                    key_of: n.key_of,
                },
                None => edge::NotifyEnv {
                    records: &mut self.records,
                    attributes: &mut self.attributes,
                    context: None,
                    key_of: &loopuse::notify_ref,
                },
            },
            curve_ref: &merge_curve_ref,
        })
    }
}

impl<O, B: FaceBrep> FaceBrep for BrepSeamObjects<'_, O, B> {
    fn brep(&self) -> &Brep {
        self.b.brep()
    }
}

impl<O: LoopObject + 'static> CurveOnClassifyBrep<O> for BrepSeamObjects<'_, O, &mut Brep> {
    fn brep_mut(&mut self) -> &mut Brep {
        self.b
    }
}

/// [`has_seam_problem_in_brep`] on the face's B-rep in place
/// ([`has_seam_problem_mut`] over [`BrepSeamObjects`]): what the seam check leaves on
/// the B-rep stays there, as upstream's `const` `HasSeamProblem` leaves it.
///
/// # Errors
///
/// Those of [`BrepSeamObjects::new`] and [`has_seam_problem`].
pub fn has_seam_problem_in_brep_mut<O: LoopObject + 'static>(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    opts: HasSeamProblemOptions<'_, O>,
) -> Result<SeamCheck<O>> {
    let mut objects = BrepSeamObjects::new(k, b, f)?;
    has_seam_problem_mut(k, f, &mut objects, opts)
}

/// The B-rep seam objects with caller-owned query state, for the mutable healer.
pub fn has_seam_problem_in_brep_cached<O: LoopObject + 'static>(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    opts: HasSeamProblemOptions<'_, O>,
    cache: &mut CurveOnClassifyCache,
) -> Result<SeamCheck<O>> {
    let objects = BrepSeamObjects::new(k, b, f)?;
    has_seam_problem_cached(k, b, f, &objects, opts, cache)
}
