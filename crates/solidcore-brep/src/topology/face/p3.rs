// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmFace`, part 3: loop orientation, UV trim curve creation, the face/face
//! intersection, degeneracy and lamina tests, composite boundary curves, tolerance
//! setting and change notification.
//!
//! Upstream: `source/SMLib/src/SmFace.cpp`, `source/SMLib/inc/SmFace.h`.
//!
//! | Rust                                         | Upstream                                  |
//! |----------------------------------------------|-------------------------------------------|
//! | [`compute_loop_orientation`], [`compute_loop_orientation_3d`] | `SmFace::ComputeLoopOrientation` |
//! | [`create_composites`], [`create_composites_with_edges`] | `SmFace::CreateComposites` |
//! | [`create_uv_trim_curves`], [`create_uv_trim_curves_notified`], [`UvTrimCurveGaps`] | `SmFace::CreateUVTrimCurves` |
//! | [`face_intersect`], [`FaceIntersectOptions`], [`FaceIntersection`], [`IntersectObject`] | `SmFace::FaceIntersect` |
//! | [`notify`]                                   | `SmFace::Notify`                          |
//! | [`set_tolerance`]                            | `SmFace::SetTolerance` (`SM_USE_OLDTOL`)  |
//! | [`is_degenerate`]                            | `SmFace::IsDegenerate`                    |
//! | [`is_closed_surface_with_vertex_loops`]      | `SmFace::IsClosedSurfaceWithVertexLoops`  |
//! | [`is_lamina`]                                | `SmFace::IsLamina`                        |
//! | [`has_consecutive_lamina_edges`]             | `SmFace::HasConsecutiveLaminaEdges`       |
//! | [`has_lamina_edge`]                          | `SmFace::HasLaminaEdge` (CO-PORTED in `topology.topology_traverser`, re-exported) |
//!
//! Deviations:
//! - **UV trim curve edit notifications.** Only the end point moves of
//!   `sm_FixUVTrimCurves` notify ([`create_uv_trim_curves_notified`], through the
//!   caller's [`NotifyEnv`]); `SmBSplineCurve::EditParameterization` of the curves
//!   `SmSurface::DropIsoCurve` builds notifies nobody (no edge use owns them yet, so no
//!   change tracker records it).
//! - **Object model.** A face is a record in the [`Brep`]'s arenas; the methods are free
//!   functions taking the B-rep and the face's id. Out-parameters are return values.
//!   Where upstream dereferences null (a face without surface, an edge without curve, an
//!   edge use without vertex use or clockwise neighbour, `GetLast` of an empty array, an
//!   uninitialised `SmPoint2d`) the port returns [`SolidError::InvalidInput`]. `SER` /
//!   `NER` returns are the callee's error or [`SolidError::Upstream`] `SM_ERR`.
//! - **`SmFace::GetEdges`** with default arguments is the co-ported
//!   `topology_traverser::face_edges`; `GetEdges(.., TRUE)` (outer loop only),
//!   `GetUpwardLoopuses`, `GetUpwardEdgeuses`, `GetUpwardVertexuses` (default arguments)
//!   and `GetBrep` call `topology::face::p4`.
//! - **The UV loop's orientation** (not upstream; #15107). `ComputeLoopOrientation`'s
//!   UV path decides from the sign of the trims' loop's certified signed area
//!   ([`crate::mass::loop_area`]), not from `ComputeProjectedLoopOrientation`'s sampled
//!   polygon area against its box (a thin loop far from the origin, whose area is far
//!   below its box's, came out zero area). An undecided sign, a failure, or a trim with
//!   no NURBS form falls through to the 3D walk, as upstream's `Unknown` and failures
//!   do; on this path `uv_bounds` still receives the samples of upstream's walk.
//! - **Statuses.** `sm_AreConnected` and `IsDegenerate` of a
//!   curve return values. Passed on as the fork does where upstream ignores them
//!   (WR-663, tangency-labs/smlib 6997962): the `Trim`, `EvaluatePoint` and
//!   `Point3DClassify` calls of `FaceIntersect` and the `sm_FixUVTrimCurves` of
//!   `CreateUVTrimCurves`. Ignored as upstream: the `NormalizedEvaluate` /
//!   `Evaluate1stDerivatives` / `PointClassify` of the quick check, the
//!   `InsertTopologyIntersections` of `IsDegenerate` and the `SetUVTrimCurve` of
//!   `CreateUVTrimCurves`; [`SolidError::Unported`] always propagates. `CreateUVTrimCurves` reads the face domain, the surface poles and the
//!   natural domain before clearing the surface owner, as upstream.
//! - **`FaceIntersect`'s classifications.** With lent B-reps ([`FaceBreps::One`] /
//!   [`FaceBreps::Two`]) both `CurveOnClassify` calls run on the faces' own B-reps
//!   ([`crate::query::face::p2::curve_on_classify_mut`]), so their lazy edits stay on
//!   them in upstream order; as queries they keep the kept face caches. So do the
//!   touching points' `Point3DClassify` calls. Every caller lends the B-reps: there is no
//!   shared variant, so nothing classifies on a copy.
//! - **`ComputeLoopOrientation`** walks with a copy of the face surface. The anonymous
//!   `SmLoopOrientationSample` / `SmLoopOrientationSampler` helpers are the private
//!   `LoopOrientationSample` / `LoopOrientationSampler`; a sampling or refinement `FALSE`
//!   with a failing status is the error, with a successful one `Unknown`. A loop use of
//!   edge type without edge uses reaches `GetLast` of an empty array on the UV path
//!   (UB-189) and returns [`SolidError::InvalidInput`].
//! - **`CreateUVTrimCurves`** takes the optional UV curves and their orientations as one
//!   argument (upstream requires both or neither). The surface owner is cleared and
//!   restored around the walk ([`face2::RescueSurfaceOwner`]), also on errors, and the
//!   scope is recorded on the B-rep ([`Brep::begin_surface_owner_cleared`]): a nested
//!   `smsurf_GetSurfaceCache` of the face's surface (an edge use's `EvaluateBinormal`)
//!   then builds no face trim and does not create the face's UV trim curves itself,
//!   as upstream, whose surface has no face meanwhile. A chosen
//!   candidate curve is moved out of its slot; unused candidates stay with the caller
//!   (upstream deletes them).
//! - **`FaceIntersect`** returns its outputs in [`FaceIntersection`] (the optional ones
//!   when asked for in [`FaceIntersectOptions`]). Its classifications refer to the
//!   surface/surface intersection curves by index ([`IntersectObject::Curve`]); with
//!   `want_cc_curves` (or any classification array) those curves are returned. The coincidence solutions of
//!   `IsDegenerate` name the curves by a handle carrying their natural interval; the
//!   objects are then switched to the edges, as upstream. All returned curves are owned
//!   (upstream hands out deleted ones through `pOptCC3DCrvs` without classification
//!   arrays, UB-193). Outputs are return values, so upstream's quirk that
//!   `pOptThisCCUVCrvs` / `pOptOtherCCUVCrvs` are never reset (they append to the
//!   caller's arrays) has no counterpart; in the coincident branch the failing-copy
//!   path replaces all four vectors with the intersector's.
//! - **Caps within the tolerance** (not upstream; WR-79, #2412). `FaceIntersect` takes a
//!   crossing curve whose cap (the region it bounds) lies within `approx_tol_3d` of both
//!   surfaces as a touching point at the cap's centre (`cap_centre_within_tolerance`):
//!   upstream's sphere closed forms collapsed such circles in the intersector itself,
//!   which loses them for every other caller.
//! - **A crossing beside a tangent curve** (not upstream; #15049). A crossing or
//!   near-tangent curve of a face pair that runs beside the pair's tangent curve, with the
//!   surfaces' separation between them within `zone_tol` by the quadratic bound of the
//!   cap rule, is the other edge of the same contact and is dropped
//!   (`crossing_beside_tangent_contact`).
//! - **`Notify`** takes the face surface's trimmed surface cache (if any) for
//!   `SM_NO_PRE_EDIT` (`SmCacheMgr::GetObjectCache(SM_OC_TRIMSRF, ..)` has no counterpart:
//!   B-rep surfaces carry no object cache) and the notification state of
//!   [`edge::NotifyEnv`]. `SE_MSG` for `SM_NO_UNKNOWN` is compiled out.
//! - **Unported callees** return [`SolidError::Unported`]: the curve constructor of
//!   `SmCurveClassification` (`intersect.curve_class_p4`), `SmFace::Point3DClassify`
//!   (`query.face_p1`). `SmEdgeuse::NormalizedEvaluate`
//!   and `GetOrCreateUVTrimCurve` are wired (`topology.edgeuse_p3`; their own unported
//!   callees still return it).
//! - **`IsClosedSurfaceWithVertexLoops`** reads the cached closure when the face
//!   properties name this face and have read its surface ([`FaceProps::has_surface`]):
//!   the properties hold no surface handle to compare with `GetSurface()`.
//! - **Bounds.** `ComputeLoopOrientation`'s refinement recurses at most 20 levels deep
//!   (upstream's own bound) within a budget of 65536 samples; every other loop is over
//!   B-rep arrays or a fixed sample count.
pub use ::solidcore_geometry::topology::face::p3::*;
use crate::methods::*;

use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::curve::composite_curve::CompositeCurve;
use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::check_memo;
use crate::geom::content::{ContentId, Digest};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, MAX_TREES};
use crate::geom::tol::{xsect_tol3d, xsect_tol_3d_from_zones};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::heal::face_props::{FaceProps, LoopObject, PropStage, Tri};
use crate::intersect::curve_class::p1::{CurveClassification, SourceReach};
use crate::intersect::curve_class::p5::{ClassGeometryMut, ExtractOptions};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::mass::loop_area::{loop_area_sign, LoopAreaSign};
use crate::mass::loop_moments::{
    pieces_length, projected_area_sign, sign_cuts, CoordinatePlane, LoopPiece,
};
use crate::math::{Point3, Vec3, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::brep::{BrepFaceServices, FaceCaches, SideObject, SidedFaceServices};
use crate::query::face::p2 as qf2;
use crate::surface::normal_cone::intersection_reach;
use crate::surface::surface::p1::map_to_2d;
use crate::surface::surface::p2::{smos_max, TsectCurveType};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::surface::volume::Volume;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{self, NotifyEnv};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse as lu1;
use crate::topology::topology as topo;
use crate::topology::topology_traverser::face_edges;
use crate::topology::vertex;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, BrepId, EdgeId, EdgeuseId, FaceId, LoopId, LoopuseId, VertexId, VertexuseId,
};
use std::collections::BTreeMap;

pub use crate::topology::topology_traverser::has_lamina_edge;

/// `GetUpwardEdgeuses(sEdgeuses, loops != NULL, loops)`: all with no loops.
pub fn upward_edgeuses(b: &Brep, f: FaceId, loops: Option<&[LoopId]>) -> Result<Vec<EdgeuseId>> {
    crate::topology::face::p4::upward_edgeuses(b, f, loops.is_some(), loops)
}

/// `GetUpwardVertexuses(sVertexuses, loops != NULL, loops)`: all with no loops.
pub fn upward_vertexuses(b: &Brep, f: FaceId, loops: Option<&[LoopId]>) -> Result<Vec<VertexuseId>> {
    crate::topology::face::p4::upward_vertexuses(b, f, loops.is_some(), loops)
}

/// `GetEdges(sEdges, NULL, TRUE)`: the edges of the outer loop only.
fn outer_loop_edges(b: &Brep, f: FaceId) -> Result<Vec<EdgeId>> {
    crate::topology::face::p4::edges(b, f, None, true, None)
}

/// `new SmCurveClassification(pCurve, sInterval, pUVCurve, sSrcZoneTol3d)`.
fn curve_classification<O: ClassObject>(
    k: &Kernel,
    curve: O,
    interval: &Extent1d,
    uv_curve: Option<O>,
    src_zone_tol_3d: f64,
) -> Result<CurveClassification<O>> {
    // the remaining constructor arguments default: no interval storage, the curve not
    // owned and current, no surfaces, no topology intersector
    CurveClassification::with_curve(
        k,
        &crate::intersect::curve_class::ClassificationInit {
            curve: Some(curve),
            interval: *interval,
            uv_curve,
            src_zone_tol_3d,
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

/// `GetSurface()->CoincidenceCheck(other, tol, rbAreCoincident, rdDist, FALSE, ..)`:
/// whether the surfaces coincide and their largest distance.
fn coincidence_check(
    k: &Kernel,
    surface: &Surface,
    other: &Surface,
    tol: f64,
) -> Result<(bool, f64)> {
    let c = surface.coincidence_check(k, other, tol, false)?;
    Ok((c.are_coincident, c.max_distance))
}

/// `pFace->Point3DClassify(sPoint, tol, TRUE, sPC)` of a face of a B-rep lent mutably
/// (the classification makes the face's trimmed cache and UV trim curves on it): the
/// point's class. A failed classification is returned (upstream ignores its status and
/// reads `SM_PC_UNKNOWN`; the fork passes it on, tangency-labs/smlib 6997962). Also the
/// test of a planar section's touch points
/// ([`crate::topology::brep::planar_section::create_planar_section_curves`]).
pub(crate) fn point_3d_classify(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    point: Point3,
    tol: f64,
) -> Result<PointClassType> {
    let mut pc = PointClassification::<EntityRef>::new(tol);
    crate::query::face::p1::point_3d_classify(
        k,
        b,
        f,
        point,
        tol,
        true,
        &mut pc,
        crate::query::face::p1::Point3dClassifyOptions::default(),
    )?;
    Ok(pc.point_class())
}

// ---- small accessors ----------------------------------------------------------------------

/// Not upstream: how far across itself the intersection curve `curve` of the two faces'
/// surfaces is known over `interval` (docs/booleans.md, "Seams and poles"): the tolerance
/// over the sine of the least angle between the surfaces along it, enclosed
/// ([`intersection_reach`]), or unbounded where none is proved. Read only where it
/// decides something, a face with a seam; a face without one meets the curve at its
/// boundary edges, within both tolerances.
fn intersection_curve_reach(
    k: &Kernel,
    faces: [(&Brep, FaceId); 2],
    curve: &Curve,
    interval: &Extent1d,
    tolerance: f64,
    seams: [Option<bool>; 2],
) -> Result<SourceReach> {
    // (#18705) the faces' seams as found once for the face pair; a face whose edges
    // could not be read is scanned here, failing as before
    let mut seam = false;
    for ((b, f), known) in faces.into_iter().zip(seams) {
        if let Some(known) = known {
            seam = seam || known;
            continue;
        }
        for e in face_edges(b, f)? {
            k.work_counters.add_seam_test();
            seam = seam || edge::face_on_both_sides(b, e, f)?;
        }
    }
    if !seam {
        return Ok(SourceReach::Unbounded);
    }
    let [(b1, f1), (b2, f2)] = faces;
    let reach = intersection_reach(
        k,
        curve,
        interval,
        surface_of(b1, f1)?,
        surface_of(b2, f2)?,
        tolerance,
    )?;
    Ok(reach.map_or(SourceReach::Unbounded, SourceReach::Across))
}

// ---- lamina tests ---------------------------------------------------------------------------

/// `IsLamina`: whether every edge of the face is lamina (`true` for a face without
/// edges).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for missing
/// topology links (those of the edge walk).
pub fn is_lamina(b: &Brep, f: FaceId) -> Result<bool> {
    let edges = face_edges(b, f)?;

    // Check each edge, returning False if any non-lamina edge is found.
    for e in edges {
        if !eu1::edge_is_lamina(b, e)? {
            return Ok(false);
        }
    }

    // arrive here when all face->Edges are lamina
    Ok(true)
}

/// `HasConsecutiveLaminaEdges`: whether two consecutive edges of the outer loop
/// (wrapping from the last to the first) are lamina.
///
/// # Errors
///
/// [`SolidError::Unported`]: `SmFace::GetEdges` of the outer loop (`topology.face_p4`).
pub fn has_consecutive_lamina_edges(b: &Brep, f: FaceId) -> Result<bool> {
    // JGU: taking advantage of GWC 603 updates. Not actually bug 603
    let edges = outer_loop_edges(b, f)?;
    let mut first_edge = false;
    let mut prior_edge = false;

    let Some(&first) = edges.first() else {
        return Ok(false);
    };

    // Check first edge
    if eu1::edge_is_lamina(b, first)? {
        first_edge = true;
        prior_edge = true;
    }

    // Check edges 1 to end
    for &e in edges.iter().skip(1) {
        if eu1::edge_is_lamina(b, e)? {
            if prior_edge {
                // Previous edge was lamina, so 2 in a row
                return Ok(true);
            }
            prior_edge = true;
        } else {
            prior_edge = false; // Reset SmBoolean, since not lamina
        }
    }

    // check first and last edge
    if first_edge && prior_edge {
        return Ok(true);
    }

    // arrive here when adjacent edges not lamina
    Ok(false)
}

// ---- tolerance and notification -----------------------------------------------------------

/// `SetTolerance`: sets the face tolerance to `new_zone_tol_3d` (only when larger with
/// `update_only_if_larger`); with `cascade_to_boundaries`, raises every face edge whose
/// tolerance is below it ([`edge::set_tolerance`] with the same flags). Upstream
/// defaults are `true`, `true`. `new_zone_tol_3d` is upstream's `SmZoneTol3d` argument:
/// a caller passing a plain double converts it first ([`crate::geom::tol::zone_tol3d`]).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of the edge walk and
/// [`edge::set_tolerance`].
pub fn set_tolerance(
    b: &mut Brep,
    f: FaceId,
    new_zone_tol_3d: f64,
    update_only_if_larger: bool,
    cascade_to_boundaries: bool,
) -> Result<()> {
    // set tolerances - when asked skip shrinking tolerances
    let face = b.face_mut(f)?;
    if !update_only_if_larger || new_zone_tol_3d > face.tolerance {
        face.tolerance = new_zone_tol_3d;
    }
    // the face's surface reads it through GetFace()
    b.sync_face_surface_tolerance(f)?;

    // when asked - make sure Edge->VertexTols at least as big as thie EdgeTol
    if cascade_to_boundaries {
        for e in face_edges(b, f)? {
            if b.edge(e)?.tolerance < new_zone_tol_3d {
                edge::set_tolerance(
                    b,
                    e,
                    new_zone_tol_3d,
                    update_only_if_larger,
                    cascade_to_boundaries,
                )?;
            }
        }
    }
    Ok(())
}

/// Every face of `b` whose tolerance is below the body's (not upstream), raised to it with its
/// edges ([`set_tolerance`], tolerances only grow): the check holds a face's tolerance at the
/// body's or above (`SmBrep` Test #6). A body whose tolerance an offset raised to cover a net it
/// fitted coarser (a runaway fit of an imported loft's offset) keeps its other faces, the ones
/// the operation copied from its input, at the tolerance they had; this states them at the
/// body's. No face of a body whose faces already are is touched.
///
/// # Errors
///
/// Those of the face walk and [`set_tolerance`].
pub fn raise_faces_to_body_tolerance(b: &mut Brep) -> Result<()> {
    let body = b.tolerance();
    for f in crate::topology::brep::p1::faces(b, None)? {
        if b.face(f)?.tolerance < body {
            set_tolerance(b, f, body, true, true)?;
        }
    }
    Ok(())
}

/// `delete pFace`: `~SmFace` notifies `SM_NO_DESTRUCTION` (`Notify(op, this, NULL,
/// NULL)` through the face's context, `GetContext()`: the environment's, else `k`'s;
/// no trim cache), whose status it ignores ([`SolidError::Unported`] propagates); the
/// surface it owns is dropped with its record; `~SmAObject` (`ClearAttributes`)
/// removes it from every attribute it uses.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; the notification's
/// [`SolidError::Unported`]; those of `ClearAttributes`.
pub fn destroy(k: &mut Kernel, b: &mut Brep, f: FaceId, env: &mut NotifyEnv<'_>) -> Result<()> {
    b.face(f)?;
    let this = (env.key_of)(EntityRef::Face(f));
    edge::with_object_context(k, env, |n| {
        ignore_status(notify(
            b,
            f,
            n,
            None,
            NotifyOperation::Destruction,
            [Some(this), None, None],
        ))
    })?;
    b.remove_face_record(f)?;
    env.attributes.clear_attributes(this.key)
}

/// `Notify`: `PreEdit` resets the rectangular-trim flag to `UNSURE` and marks the
/// surface's trimmed surface cache (`trim_cache`, else the one the surface keeps) as modified; `PostEdit`,
/// `SplitInBrep`, `ChangeGeometry` and `Split` are passed to every edge use and vertex
/// use of the upward face use (clearing their cached UV trim curves and gaps); then the
/// notification goes to `SmTopology::Notify`.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::Unported`] for the edit
/// notifications (`GetUpwardEdgeuses`, `topology.face_p4`); those of the edge use,
/// vertex use and topology notifications.
pub fn notify(
    b: &mut Brep,
    f: FaceId,
    env: &mut NotifyEnv<'_>,
    trim_cache: Option<&mut TrimSrfCache<EntityRef>>,
    operation: NotifyOperation,
    data: [Option<ObjectRef>; 3],
) -> Result<()> {
    notify_loops(b, f, env, trim_cache, operation, data, None)
}

/// [`notify`] with the walk over edge uses and vertex uses limited to the uses of
/// `loops` that are on the face (`GetUpwardEdgeuses`/`GetUpwardVertexuses` with target
/// loops); `None` (or no loop) walks the whole face, as [`notify`].
///
/// Not upstream (#12063): for an edit that changes only some loops of a face, such as a
/// loop moved onto or off it, the uses of its other loops keep their vertices, curves
/// and surface, so their cached UV trims and gaps stay right and need no notice.
///
/// # Errors
///
/// Those of [`notify`].
pub fn notify_loops(
    b: &mut Brep,
    f: FaceId,
    env: &mut NotifyEnv<'_>,
    trim_cache: Option<&mut TrimSrfCache<EntityRef>>,
    operation: NotifyOperation,
    data: [Option<ObjectRef>; 3],
    loops: Option<&[LoopId]>,
) -> Result<()> {
    use NotifyOperation as N;
    let loops = loops.filter(|l| !l.is_empty());
    let [d1, d2, d3] = data;
    match operation {
        N::PreEdit => {
            // m_bRectangularTrim: UNSURE = Not yet set
            b.face_mut(f)?.rectangular_trim = face2::UNSURE;
            // the cache given, else the surface's own (GetObjectCache)
            if let Some(sc) = trim_cache {
                sc.base_mut().face_was_modified = true;
            } else if let Some(s) = b.face(f)?.surface.as_ref() {
                s.mark_trim_cache_face_modified();
            }
        }
        N::PostEdit | N::SplitInBrep | N::ChangeGeometry | N::Split => {
            // pass the notify call along to all Vertexuses, Edgeuses, and
            // Edgeuse->Vertexuses so that those can clean up their cached gaps
            //
            // (not upstream, #14329) An edge use's `PostEdit` changes nothing of it and
            // no record or attribute (`SmTopology` and `SmAObject` act on other
            // operations only), so with no notify callback in the context to see it,
            // the walk over the face's edge uses is skipped. It ran once per edge added
            // to a face, over every edge use of that face: building the cap of an
            // outline of N lines cost O(N²).
            let listened = env
                .context
                .as_deref()
                .is_some_and(crate::geom::context::Context::has_notify_observers);
            if operation == N::PostEdit && !listened {
                // (not upstream, #14329) An edge use's `PostEdit` changes nothing of it,
                // and `topo::notify` -> `a_object::notify` -> `object::notify` is a pure
                // no-op on `PostEdit` with no notify callback. Walk only the selected
                // loopuses inline (zero Vec allocation when no cached gaps are initialized)
                // and reset only vertex uses whose gaps are initialized (or dangling, so
                // error ordering matches `vu1::notify`).
                let mut reset_vus: Vec<VertexuseId> = Vec::new();
                {
                    let Some(fu) = b.face(f)?.faceuse else {
                        return Ok(());
                    };
                    let max_steps = b.edgeuses().len();
                    let visit_lu =
                        |lu: LoopuseId, reset_vus: &mut Vec<VertexuseId>| -> Result<()> {
                            use crate::topology::LoopuseStart;
                            match b.loopuse(lu)?.start {
                                LoopuseStart::Vertexuse(Some(vu)) => {
                                    #[cfg(feature = "test-support")]
                                    tests::VERTEX_USE_NOTICES.with(|n| n.set(n.get() + 1));
                                    match b.vertexuse(vu) {
                                        Ok(r)
                                            if !r.vertex_edge_gap.is_init()
                                                && !r.vertex_face_gap.is_init() => {}
                                        _ => reset_vus.push(vu),
                                    }
                                }
                                LoopuseStart::Vertexuse(None) => {
                                    return Err(SolidError::invalid_input(
                                        "topology::face::p4",
                                        "GetUpwardVertexuses: edge use without vertex use",
                                    ));
                                }
                                LoopuseStart::Unknown | LoopuseStart::Edgeuse(None) => {}
                                LoopuseStart::Edgeuse(Some(start)) => {
                                    let mut steps = 0usize;
                                    let mut eu = Some(start);
                                    while let Some(cur) = eu {
                                        if steps > max_steps {
                                            return Err(SolidError::invalid_input(
                                                "topology::loopuse",
                                                "loop use CCW chain does not close",
                                            ));
                                        }
                                        steps += 1;
                                        let rec = b.edgeuse(cur)?;
                                        let Some(vu) = rec.vertexuse else {
                                            return Err(SolidError::invalid_input(
                                                "topology::face::p4",
                                                "GetUpwardVertexuses: edge use without vertex use",
                                            ));
                                        };
                                        #[cfg(feature = "test-support")]
                                        tests::VERTEX_USE_NOTICES.with(|n| n.set(n.get() + 1));
                                        match b.vertexuse(vu) {
                                            Ok(r)
                                                if !r.vertex_edge_gap.is_init()
                                                    && !r.vertex_face_gap.is_init() => {}
                                            _ => reset_vus.push(vu),
                                        }
                                        eu = rec.ccw;
                                        if eu == Some(start) {
                                            break;
                                        }
                                    }
                                }
                            }
                            Ok(())
                        };
                    let faceuse = b.faceuse(fu)?;
                    if let Some(target_loops) = loops {
                        for &l in target_loops {
                            let lu = b.loop_(l)?.loopuse.ok_or_else(|| {
                                SolidError::invalid_input(
                                    "topology::edgeuse::p1",
                                    "GetLoopuses: loop without loop use",
                                )
                            })?;
                            if b.loopuse(lu)?.faceuse == Some(fu) {
                                visit_lu(lu, &mut reset_vus)?;
                                continue;
                            }
                            let other = b.loopuse(lu)?.mate.ok_or_else(|| {
                                SolidError::invalid_input(
                                    "topology::edgeuse::p1",
                                    "GetLoopuses: loop use without other loop use",
                                )
                            })?;
                            if b.loopuse(other)?.faceuse == Some(fu) {
                                visit_lu(other, &mut reset_vus)?;
                            }
                        }
                    } else {
                        for &lu in &faceuse.loopuses {
                            visit_lu(lu, &mut reset_vus)?;
                        }
                    }
                }
                for vu in reset_vus {
                    let r = b.vertexuse_mut(vu)?;
                    r.vertex_edge_gap.reset();
                    r.vertex_face_gap.reset();
                }
                return Ok(());
            }
            let eus = {
                #[cfg(feature = "test-support")]
                tests::EDGE_USE_WALKS.with(|n| n.set(n.get() + 1));
                upward_edgeuses(b, f, loops)?
            };
            let vus = upward_vertexuses(b, f, loops)?;
            #[cfg(feature = "test-support")]
            tests::VERTEX_USE_NOTICES.with(|n| n.set(n.get() + vus.len() as u64));
            for eu in eus {
                let this = (env.key_of)(EntityRef::Edgeuse(eu));
                eu2::notify(
                    b,
                    eu,
                    &mut *env.records,
                    &mut *env.attributes,
                    env.context.as_deref_mut(),
                    operation,
                    this,
                    data,
                )?;
            }
            for vu in vus {
                let this = (env.key_of)(EntityRef::Vertexuse(vu));
                vu1::notify(
                    b,
                    vu,
                    &mut *env.records,
                    &mut *env.attributes,
                    env.context.as_deref_mut(),
                    operation,
                    this,
                    data,
                )?;
            }
        }
        // SM_NO_UNKNOWN: SE_MSG only (compiled out of the release build)
        _ => {}
    }

    // Propagate notification up hierarchy
    let this = (env.key_of)(EntityRef::Face(f));
    topo::notify(
        &mut *env.records,
        &mut *env.attributes,
        env.context.as_deref_mut(),
        operation,
        this,
        d1,
        d2,
        d3,
    )
}

// ---- composites ---------------------------------------------------------------------------

/// `CreateComposites`: one closed composite curve per loop of the face use with
/// orientation `SM_OT_SAME`, made of copies of the loop's 3D edge curves with their
/// senses (`false` for an edge use running opposite to its loop). The B-rep is mutable:
/// `CreateCurvesFromFace` may create missing UV trim curves.
///
/// # Errors
///
/// Those of [`face2::create_curves_from_face`] (including [`SolidError::Unported`] for
/// edge loops); [`SolidError::InvalidInput`] when the loop counts exceed the curves or
/// orientations returned (upstream reads past them).
pub fn create_composites(k: &Kernel, b: &mut Brep, f: FaceId) -> Result<Vec<CompositeCurve>> {
    Ok(create_composites_with_edges(k, b, f)?
        .into_iter()
        .map(|(composite, _)| composite)
        .collect())
}

/// [`create_composites`], each composite with the edge of each of its segments, in
/// segment order (not upstream: the skin's face sources, tangency-labs/solidcore#3139).
///
/// # Errors
///
/// Those of [`create_composites`].
pub fn create_composites_with_edges(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
) -> Result<Vec<(CompositeCurve, Vec<EdgeId>)>> {
    // init output
    let mut composites = Vec::new();

    // Create List of Curves from Face Loops
    let fc = face2::create_curves_from_face(k, b, f, OrientType::Same, true, false)?;
    let mut curves = fc.curves_3d.unwrap_or_default().into_iter();
    let mut edges = fc.edges.into_iter();

    // for every loop
    let mut count = 0usize;
    for &num_crv in &fc.curve_loops {
        let mut senses = Vec::new();
        let mut loop_curves = Vec::new();
        let mut loop_edges = Vec::new();

        // for every edge in the loop
        for _ in 0..num_crv {
            let curve = curves
                .next()
                .ok_or_else(|| null("CreateComposites: fewer curves than loop edges"))?;
            let orient = fc
                .curve_orients
                .get(count)
                .copied()
                .ok_or_else(|| null("CreateComposites: fewer orientations than curves"))?;
            count += 1;

            // build Curve and Senses array
            loop_curves.push(curve);
            senses.push(orient != OrientType::Opposite);
            // (the edges add no failure: a caller checks there is one per segment)
            loop_edges.extend(edges.next());
        }

        // build CompositeCurve
        composites.push((
            CompositeCurve::with_curves(3, loop_curves, true, Some(&senses), None)?,
            loop_edges,
        ));
    }

    // all done
    Ok(composites)
}

/// [`compute_loop_orientation`] with `do_3d_loop_computation` (`TRUE`), which reads the
/// B-rep only: the UV trim curves are neither used nor made.
///
/// # Errors
///
/// As [`compute_loop_orientation`].
pub fn compute_loop_orientation_3d(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    l: LoopId,
    mut uv_bounds: Option<&mut Extent2d>,
) -> Result<OrientType> {
    // init output
    if let Some(bounds) = uv_bounds.as_deref_mut() {
        *bounds = Extent2d::new();
    }

    // get Loopuses
    let (lu1, _lu2) = lu1::loop_loopuses(b, l)?;

    // VertexLoops are InnerLoops
    if lu1::is_vertex_loopuse(b, lu1)? {
        return Ok(OrientType::Opposite);
    }
    let edgeuses = lu1::edgeuses(b, lu1, None, None)?;
    loop_orientation_3d(k, b, f, &edgeuses, uv_bounds)
}

// ---- degeneracy ---------------------------------------------------------------------------

/// The geometry behind the edge handles of [`is_degenerate`]'s classifications.
pub struct EdgeGeometry<'a> {
    b: &'a Brep,
}

impl ClassGeometry<EntityRef> for EdgeGeometry<'_> {
    fn curve(&self, o: EntityRef) -> Option<&Curve> {
        match o {
            EntityRef::Edge(e) => self.b.edge(e).ok()?.curve.as_ref(),
            _ => None,
        }
    }
    fn surface(&self, o: EntityRef) -> Option<&Surface> {
        match o {
            EntityRef::Face(f) => self.b.face(f).ok()?.surface.as_ref(),
            _ => None,
        }
    }
    fn volume(&self, _o: EntityRef) -> Option<&Volume> {
        None
    }
    fn point(&self, o: EntityRef) -> Option<Point3> {
        match o {
            EntityRef::Vertex(v) => Some(self.b.vertex(v).ok()?.point),
            _ => None,
        }
    }
    // the handles are the face's B-rep entities: the topology members
    // (`SmEdge::GetTolerance`, ...) read them there
    fn topology_entity(&self, o: EntityRef) -> Option<(&Brep, EntityRef)> {
        Some((self.b, o))
    }
    fn topology_handle(&self, e: EntityRef) -> Option<EntityRef> {
        Some(e)
    }
}

/// The curve objects of [`is_degenerate`]'s coincidence solutions (upstream passes the
/// edge curves): their natural intervals.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveHandle(Extent1d);

impl SolutionObject for CurveHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }
    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.0)
    }
}

/// `IsClosedSurfaceWithVertexLoops`: whether the face is a whole closed surface whose
/// only boundaries are isolated vertex loops (closed in U and V, or closed in one
/// direction with poles at both ends of the other). Isolated vertices do not trim a
/// closed surface to a smaller patch. `opt_face_props` (upstream default `None`) gives
/// the cached closure when it describes this face and stage 2 has set it.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of the loop use queries, the
/// closure tests and the singularities.
pub fn is_closed_surface_with_vertex_loops<O: LoopObject>(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    opt_face_props: Option<&FaceProps<O>>,
) -> Result<bool> {
    let Some(fu) = b.face(f)?.faceuse else {
        return Ok(false);
    };
    let Some(surface) = face2::surface(b, f)? else {
        return Ok(false);
    };
    let loopuses = &b.faceuse(fu)?.loopuses;
    if loopuses.is_empty() {
        return Ok(false);
    }
    for &lu in loopuses {
        if !lu1::is_vertex_loopuse(b, lu)? {
            return Ok(false);
        }
    }

    // Stage 2 sets closure before calling HasSeamProblem, while its stage is 2a.
    if let Some(props) = opt_face_props {
        if props.face == Some(f)
            && props.has_surface
            && props.prop_stage >= PropStage::Stage2A
            && props.closed_surf != Tri::Unsure
        {
            return Ok(props.closed_surf == Tri::True);
        }
    }

    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let face_tol = face2::tolerance(b, f)?;
    let xsect_tol = xsect_tol_3d_from_zones(k, face_tol, face_tol);
    let closed_u = surface
        .is_closed(k, &domain, SurfParamType::U, Some(xsect_tol), false)?
        .0;
    let closed_v = surface
        .is_closed(k, &domain, SurfParamType::V, Some(xsect_tol), false)?
        .0;
    let poles = surface
        .get_singularities_of_face(k, face_tol, false, false)?
        .singular;

    Ok((closed_u && closed_v)
        || (closed_u && (poles & SS_VMIN) != 0 && (poles & SS_VMAX) != 0)
        || (closed_v && (poles & SS_UMIN) != 0 && (poles & SS_UMAX) != 0))
}

/// `IsDegenerate`: whether every edge of the face is degenerate or completely
/// coincident with other edges of the face (all its boundaries within tolerance of
/// other boundaries). Unless `skip_quick_check`, a point stepped `2 * tol` into the
/// face from the first non-degenerate edge that classifies inside the face proves it
/// non-degenerate. `opt_zone_tol_3d` replaces the edge (and step) tolerances. Upstream
/// defaults: `false`, `None`.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for an edge
/// without curve; those of the degeneracy tests; [`SolidError::Unported`] (the
/// classification of a curve, `intersect.curve_class_p4`; `NormalizedEvaluate`;
/// `InsertTopologyIntersections`). A failing coincidence check returns `false`, as
/// upstream.
#[allow(clippy::too_many_lines)] // one upstream routine
pub fn is_degenerate(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    skip_quick_check: bool,
    opt_zone_tol_3d: Option<f64>,
) -> Result<bool> {
    // A missing natural boundary does not make the retained closed surface a sliver.
    if is_closed_surface_with_vertex_loops::<EntityRef>(k, b, f, None)? {
        return Ok(false);
    }

    // return value
    let mut face_degenerate = true;

    // locals
    let mut non_degen_edgeuse: Option<EdgeuseId> = None;

    // get Face->edges
    let edges = face_edges(b, f)?;
    let mut classify: Vec<Option<CurveClassification<EntityRef>>> = Vec::new();

    // for every edge - check for degeneracy
    for &e in &edges {
        let interval = b.edge(e)?.interval;
        let edge_tol = b.edge(e)?.tolerance;
        let zone_tol = opt_zone_tol_3d.unwrap_or(edge_tol);

        // when edge is degenerate - its classification is NULL
        if edge_curve(b, e)?.is_degenerate(k, zone_tol, Some(&interval))? {
            classify.push(None);
        } else {
            classify.push(Some(curve_classification(
                k,
                EntityRef::Edge(e),
                &interval,
                None,
                edge_tol,
            )?));

            // init pNonDegenEdgeuse with 1st NonDegen Edge->Edgeuse connected to this face
            if non_degen_edgeuse.is_none() {
                non_degen_edgeuse = edge::upward_edgeuse_of_face(b, e, Some(f))?;
            }
        }
    }

    // no work - all Face->edges are degen
    let Some(non_degen_eu) = non_degen_edgeuse else {
        return Ok(true);
    };

    // 1st quick check - Step into face by 2*tol from 1st NonDegenEdge NearMidPt
    if !skip_quick_check {
        let face_zone_tol = face2::tolerance(b, f)?;
        let non_degen_edge = eu1::edge(b, non_degen_eu)?
            .ok_or_else(|| null("IsDegenerate: edge use without edge"))?;
        let edge_zone_tol = b.edge(non_degen_edge)?.tolerance;

        // evaluate pNonDegenEdgeuse OffsetIntoFace pt near EdgeMidPoint
        if let Some((uv_pt, uv_deriv)) =
            ignored(normalized_evaluate(k, b, non_degen_eu, 0.51, true, true))?
        {
            let uv_deriv = uv_deriv.unwrap_or(Vec3::UNDEF);
            // Rotate the UV derivative 90 degrees CCW: points 'inside' face.
            let mut uv_deriv = Vec3::new(-uv_deriv.y, uv_deriv.x, uv_deriv.z);

            // We have to get the magnitude of this vector in 3d.
            let uv_2d = Point2::new(uv_pt.x, uv_pt.y);
            let eval = ignored(surface_of(b, f)?.evaluate_1st_derivatives(k, uv_2d, false, false))?;
            if let Some((_srf_pt, su, sv)) = eval {
                // get 3d vector from edge pointing into face - sized to Edge 1st Deriv
                let vec_3d = su * uv_deriv.x + sv * uv_deriv.y;
                let len_3d = vec_3d.length();

                // when 3d vector length is larger than FaceZoneTol3d - resize it to
                // 2*FaceZoneTol3d and classify
                if len_3d > face_zone_tol {
                    uv_deriv *= match opt_zone_tol_3d {
                        Some(t) => 2.0 * t / len_3d,
                        None => 2.0 * face_zone_tol / len_3d,
                    };
                    let uv_test_pt = Point2::new(uv_pt.x + uv_deriv.x, uv_pt.y + uv_deriv.y);
                    let mut pc = PointClassification::<EntityRef>::new(face_zone_tol);
                    let classified = ignored(qf2::point_classify(
                        k,
                        b,
                        f,
                        uv_test_pt,
                        &mut pc,
                        qf2::PointClassifyOptions {
                            src_zone_tol_3d: edge_zone_tol,
                            do_boundary_intersections: false,
                            use_uv_classification: true,
                            ..qf2::PointClassifyOptions::default()
                        },
                    ))?;

                    // if the point classify is in the face - the face is not degenerate
                    if classified.is_some() && pc.point_class() == PointClassType::Face {
                        return Ok(false);
                    }
                }
            }
        }
    }

    // arrive here: Quick check was skipped or failed to identify the face as
    // NonDegenerate - find and mark every nonDegenerate edge/edge coincidence
    let mut coincidences = vec![false; edges.len()];

    // for every FaceEdge - check for coincidence with some other FaceEdge
    for ii in 0..edges.len() {
        let e1 = edges
            .get(ii)
            .copied()
            .ok_or_else(|| null("IsDegenerate: edge index"))?;
        let zone_tol1 = opt_zone_tol_3d.unwrap_or(b.edge(e1)?.tolerance);

        // skip degenerate edges
        if classify.get(ii).and_then(Option::as_ref).is_none() {
            continue;
        }

        // compare Edge1 with all other nonDegenerate edges for coincidence
        for jj in ii + 1..edges.len() {
            let e2 = edges
                .get(jj)
                .copied()
                .ok_or_else(|| null("IsDegenerate: edge index"))?;
            let zone_tol2 = opt_zone_tol_3d.unwrap_or(b.edge(e2)?.tolerance);
            let xsect_tol = xsect_tol_3d_from_zones(k, zone_tol1, zone_tol2);

            // skip degenerate edges or if they are both known to be coincident
            let c1 = coincidences.get(ii).copied().unwrap_or(false);
            let c2 = coincidences.get(jj).copied().unwrap_or(false);
            if classify.get(jj).and_then(Option::as_ref).is_none() || (c1 && c2) {
                continue;
            }

            // check for coincidence (the pre SM_TOLERANT_XSECT version, no snapping)
            let ivl1 = b.edge(e1)?.interval;
            let ivl2 = b.edge(e2)?.interval;
            let curve1 = edge_curve(b, e1)?;
            let curve2 = edge_curve(b, e2)?;
            let found = curve1.global_coincidence_checker(
                k,
                &ivl1,
                curve2,
                &ivl2,
                xsect_tol,
                false,
                [
                    Some(CurveHandle(curve1.natural_interval())),
                    Some(CurveHandle(curve2.natural_interval())),
                ],
            );

            // failure case - quit and return False as the do the least harm answer
            let found = match found {
                Ok(c) => c,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => return Ok(false),
            };

            // Solution objects are SmCurve pointers. For Compatibility with upcoming
            // calls switch solution objects from SmCurve to SmEdge pointers
            let solutions: Vec<Solution<EntityRef>> = found
                .solutions
                .iter()
                .map(|sol| Solution {
                    solution_type: sol.solution_type,
                    num_variables: sol.num_variables,
                    start: sol.start,
                    end: sol.end,
                    num_objects: sol.num_objects,
                    objects: {
                        let mut o = [None; MAX_TREES];
                        if let Some(x) = o.get_mut(0) {
                            *x = Some(EntityRef::Edge(e1));
                        }
                        if let Some(x) = o.get_mut(1) {
                            *x = Some(EntityRef::Edge(e2));
                        }
                        o
                    },
                    nodes: sol.nodes,
                    contact: sol.contact,
                    unique: sol.unique,
                    shared_contact: sol.shared_contact,
                    limit_root: sol.limit_root,
                })
                .collect();

            if !solutions.is_empty() {
                let geometry = EdgeGeometry { b };
                // insert any GlobalCoincidenceChecker() solutions into both curve
                // classifications
                let (left, right) = classify.split_at_mut(jj);
                let cc1 = left
                    .get_mut(ii)
                    .and_then(Option::as_mut)
                    .ok_or_else(|| null("IsDegenerate: classification"))?;
                let cc2 = right
                    .first_mut()
                    .and_then(Option::as_mut)
                    .ok_or_else(|| null("IsDegenerate: classification"))?;
                // statuses ignored upstream
                ignore_status(cc1.insert_topology_intersections(k, &geometry, &solutions, 0))?;
                ignore_status(cc2.insert_topology_intersections(k, &geometry, &solutions, 1))?;

                // done with this edge once it is completely coincident
                if cc1.is_coincident(k, &geometry, &ivl1, zone_tol1)? {
                    if let Some(c) = coincidences.get_mut(ii) {
                        *c = true;
                    }
                }
                if cc2.is_coincident(k, &geometry, &ivl2, zone_tol2)? {
                    if let Some(c) = coincidences.get_mut(jj) {
                        *c = true;
                    }
                }
            }
        }

        // when CrvClassification for pEdge1 is completely coincident
        let ivl1 = b.edge(e1)?.interval;
        let cc1 = classify
            .get(ii)
            .and_then(Option::as_ref)
            .ok_or_else(|| null("IsDegenerate: classification"))?;
        if !coincidences.get(ii).copied().unwrap_or(false)
            && cc1.is_coincident(k, &EdgeGeometry { b }, &ivl1, zone_tol1)?
        {
            if let Some(c) = coincidences.get_mut(ii) {
                *c = true;
            }
        }

        // If pEdge1 is not degenerate and not completely coincident the face is not
        // degenerate
        if !coincidences.get(ii).copied().unwrap_or(false) {
            face_degenerate = false;
            break;
        }
    }

    // all done
    Ok(face_degenerate)
}

// ---- face/face intersection ---------------------------------------------------------------

/// The objects [`face_intersect`]'s classifications refer to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntersectObject {
    /// The surface/surface intersection curve at this index
    /// ([`FaceIntersection::cc_curves_3d`]).
    Curve(usize),
    /// The UV curve of intersection curve `.0` on this face (`.1 == false`) or the
    /// other face.
    UvCurve(usize, bool),
    /// The surface of a face. As for [`IntersectObject::UvCurve`], `.1` is the side:
    /// `false` for an object of this face's B-rep, `true` for one of the other face's
    /// (always `false` when both faces are in one B-rep).
    Surface(FaceId, bool),
    /// The 3D curve of an edge (`.1`: the side).
    EdgeCurve(EdgeId, bool),
    /// The UV trim curve stored on an edge use (`.1`: the side).
    Trim(EdgeuseId, bool),
    /// A topology entity (`.1`: the side).
    Topology(EntityRef, bool),
    /// A surface owned by no face, held by the adapter at this index: the
    /// `pOptIntersectionSurface` of `SmBrep::MergeCurvesOnSurface`
    /// ([`crate::topology::brep::p10::merge_curves_on_surface_through_surface`]).
    /// `IntersectObjects` resolves none; the adapter that holds such surfaces
    /// resolves them.
    FreeSurface(usize),
}

impl ClassObject for IntersectObject {
    fn class_kind(&self) -> ClassObjectKind {
        match self {
            Self::Curve(_) | Self::UvCurve(..) | Self::EdgeCurve(..) | Self::Trim(..) => {
                ClassObjectKind::Curve
            }
            Self::Surface(..) | Self::FreeSurface(_) => ClassObjectKind::Surface,
            Self::Topology(e, _) => e.class_kind(),
        }
    }
}

/// The options of [`face_intersect`]: which optional outputs are wanted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[allow(clippy::struct_excessive_bools)] // upstream's optional output pointers
pub struct FaceIntersectOptions {
    /// `pOptThisUVCurves`.
    pub want_this_uv_curves: bool,
    /// `pOptOtherUVCurves`.
    pub want_other_uv_curves: bool,
    /// `pOpt3DPoints`.
    pub want_points: bool,
    /// `pOptThisCrvClasses`.
    pub want_this_classes: bool,
    /// `pOptOtherCrvClasses`.
    pub want_other_classes: bool,
    /// `pOptCC3DCrvs`, `pOptThisCCUVCrvs`, `pOptOtherCCUVCrvs`. The curves are returned
    /// also when either classification array is requested (the classifications index
    /// them).
    pub want_cc_curves: bool,
    /// `pbOptCoincidenceFlag`: whether the surfaces are known to be coincident (`None`:
    /// run the coincidence check).
    pub coincidence: Option<bool>,
}

/// The outputs of [`face_intersect`].
#[derive(Debug, Clone, Default)]
pub struct FaceIntersection {
    /// `r3DCurves`: the intersection curves lying in both faces.
    pub curves_3d: Vec<Curve>,
    /// `pOptThisUVCurves`: their UV curves on this face (when asked).
    pub this_uv_curves: Option<Vec<Option<Curve>>>,
    /// `pOptOtherUVCurves`: their UV curves on the other face (when asked).
    pub other_uv_curves: Option<Vec<Option<Curve>>>,
    /// `pOpt3DPoints`: single-point intersections (when asked).
    pub points_3d: Option<Vec<Point3>>,
    /// `pOptThisCrvClasses`: this face's classification of every surface/surface curve
    /// that yielded curves (when asked).
    pub this_classes: Option<Vec<CurveClassification<IntersectObject>>>,
    /// `pOptOtherCrvClasses`: the other face's classifications (when asked).
    pub other_classes: Option<Vec<CurveClassification<IntersectObject>>>,
    /// `pOptCC3DCrvs`: the surface/surface intersection curves (when asked).
    pub cc_curves_3d: Option<Vec<Curve>>,
    /// `pOptThisCCUVCrvs`: their UV curves on this surface (when asked).
    pub cc_this_uv_curves: Option<Vec<Option<Curve>>>,
    /// `pOptOtherCCUVCrvs`: their UV curves on the other surface (when asked).
    pub cc_other_uv_curves: Option<Vec<Option<Curve>>>,
}

/// The classification objects of [`face_intersect`] (also used by
/// `topology::brep::p7`'s `MergeSelfIntersectionCurves`).
pub struct IntersectObjects<'a> {
    /// The B-rep of this face (objects of side `false`).
    pub b: &'a Brep,
    /// The B-rep of the other face (objects of side `true`; `b` for one B-rep).
    pub other: &'a Brep,
    /// The side of the objects the classification callbacks name.
    pub side: bool,
    /// The curves behind [`IntersectObject::Curve`].
    pub curves_3d: &'a [Curve],
    /// The curves behind [`IntersectObject::UvCurve`] `(i, false)`.
    pub uv1: &'a [Option<Curve>],
    /// The curves behind [`IntersectObject::UvCurve`] `(i, true)`.
    pub uv2: &'a [Option<Curve>],
}

impl qf2::CurveOnClassifyObjects<IntersectObject> for IntersectObjects<'_> {
    fn face(&self, f: FaceId) -> IntersectObject {
        IntersectObject::Topology(EntityRef::Face(f), self.side)
    }
    fn vertex(&self, v: VertexId) -> IntersectObject {
        IntersectObject::Topology(EntityRef::Vertex(v), self.side)
    }
    fn edge(&self, e: EdgeId) -> IntersectObject {
        IntersectObject::Topology(EntityRef::Edge(e), self.side)
    }
    fn vertexuse(&self, vu: VertexuseId) -> IntersectObject {
        IntersectObject::Topology(EntityRef::Vertexuse(vu), self.side)
    }
    fn edgeuse(&self, eu: EdgeuseId) -> IntersectObject {
        IntersectObject::Topology(EntityRef::Edgeuse(eu), self.side)
    }
    fn edge_curve(&self, e: EdgeId) -> IntersectObject {
        IntersectObject::EdgeCurve(e, self.side)
    }
    fn trim_curve(&self, eu: EdgeuseId) -> IntersectObject {
        IntersectObject::Trim(eu, self.side)
    }
    fn face_surface(&self, f: FaceId) -> Option<IntersectObject> {
        Some(IntersectObject::Surface(f, self.side))
    }
    fn loop_id(&self, tgt_loop: IntersectObject) -> Option<LoopId> {
        match tgt_loop {
            IntersectObject::Topology(EntityRef::Loop(l), _) => Some(l),
            _ => None,
        }
    }
}

impl<'a> IntersectObjects<'a> {
    /// The B-rep of the objects of `side`.
    fn brep(&self, side: bool) -> &'a Brep {
        if side {
            self.other
        } else {
            self.b
        }
    }

    /// [`ClassGeometry::curve`] for the borrowed lifetime (a mutable adapter over the
    /// same objects answers from a view of its own fields).
    pub(crate) fn object_curve(&self, o: IntersectObject) -> Option<&'a Curve> {
        match o {
            IntersectObject::Curve(i) => self.curves_3d.get(i),
            IntersectObject::UvCurve(i, false) => self.uv1.get(i)?.as_ref(),
            IntersectObject::UvCurve(i, true) => self.uv2.get(i)?.as_ref(),
            IntersectObject::EdgeCurve(e, side) => self.brep(side).edge(e).ok()?.curve.as_ref(),
            IntersectObject::Trim(eu, side) => eu1::uv_trim_curve(self.brep(side), eu).ok()?.0,
            IntersectObject::Surface(..)
            | IntersectObject::Topology(..)
            | IntersectObject::FreeSurface(_) => None,
        }
    }

    /// [`ClassGeometry::surface`] for the borrowed lifetime.
    pub(crate) fn object_surface(&self, o: IntersectObject) -> Option<&'a Surface> {
        match o {
            IntersectObject::Surface(f, side) => self.brep(side).face(f).ok()?.surface.as_ref(),
            _ => None,
        }
    }

    /// [`ClassGeometry::topology_entity`] for the borrowed lifetime.
    pub(crate) fn object_entity(&self, o: IntersectObject) -> Option<(&'a Brep, EntityRef)> {
        match o {
            IntersectObject::Topology(e, side) => Some((self.brep(side), e)),
            _ => None,
        }
    }

    fn distinct_breps(&self) -> [&'a Brep; 2] {
        [self.b, self.other]
    }

    /// [`ClassGeometry::owner_entity`] for the borrowed lifetime.
    pub(crate) fn object_owner_entity(&self, owner: ObjectRef) -> Option<(&'a Brep, EntityRef)> {
        let same = core::ptr::eq(self.b, self.other);
        let breps = self.distinct_breps();
        let slice = if same { &breps[..1] } else { &breps[..] };
        if owner.type_code == edge::TYPE {
            for &b in slice {
                for e in b.edges().ids() {
                    let entity = EntityRef::Edge(e);
                    if b.geometry_owner_key(entity) == Some(owner)
                        || b.notify_serial().is_some_and(|s| {
                            crate::topology::brep::p3::topology_ref(s, entity) == owner
                        })
                    {
                        return Some((b, entity));
                    }
                }
            }
            let mut fallback = None;
            for &b in slice {
                for e in b.edges().ids() {
                    let actual = b.edge(e).ok().and_then(|r| r.curve.as_ref()?.owner());
                    if actual == Some(owner)
                        && crate::topology::brep::p1::default_edge_owner(b, e) == owner
                    {
                        if fallback.is_some() {
                            return None;
                        }
                        fallback = Some((b, EntityRef::Edge(e)));
                    }
                }
            }
            return fallback;
        }
        if owner.type_code == face2::TYPE {
            for &b in slice {
                for f in b.faces().ids() {
                    let entity = EntityRef::Face(f);
                    if b.geometry_owner_key(entity) == Some(owner)
                        || b.notify_serial().is_some_and(|s| {
                            crate::topology::brep::p3::topology_ref(s, entity) == owner
                        })
                    {
                        return Some((b, entity));
                    }
                }
            }
            let mut fallback = None;
            for &b in slice {
                for f in b.faces().ids() {
                    let actual = b.face(f).ok().and_then(|r| r.surface.as_ref()?.owner());
                    if actual == Some(owner)
                        && crate::topology::brep::p1::default_face_owner(b, f) == owner
                    {
                        if fallback.is_some() {
                            return None;
                        }
                        fallback = Some((b, EntityRef::Face(f)));
                    }
                }
            }
            return fallback;
        }
        None
    }

    /// [`ClassGeometry::owner_of`] for the borrowed lifetime.
    pub(crate) fn object_owner_of(&self, owner: ObjectRef) -> Option<ObjectRef> {
        if owner.type_code != eu1::TYPE {
            return None;
        }
        let same = core::ptr::eq(self.b, self.other);
        let breps = self.distinct_breps();
        let slice = if same { &breps[..1] } else { &breps[..] };
        let edge_owner_in = |b: &Brep, e: EdgeId| -> ObjectRef {
            b.geometry_owner_key(EntityRef::Edge(e))
                .or_else(|| b.edge(e).ok()?.curve.as_ref()?.owner())
                .unwrap_or_else(|| crate::topology::brep::p1::default_edge_owner(b, e))
        };
        for &b in slice {
            for eu in b.edgeuses().ids() {
                let entity = EntityRef::Edgeuse(eu);
                if b.notify_serial()
                    .is_some_and(|s| crate::topology::brep::p3::topology_ref(s, entity) == owner)
                {
                    let e = eu1::edge(b, eu).ok()??;
                    return Some(edge_owner_in(b, e));
                }
            }
        }
        let mut fallback = None;
        for &b in slice {
            for eu in b.edgeuses().ids() {
                let actual = b
                    .edgeuse(eu)
                    .ok()
                    .and_then(|r| r.uv_trim_curve.as_ref()?.owner());
                if actual == Some(owner) {
                    let e = eu1::edge(b, eu).ok()??;
                    if fallback.is_some() {
                        return None;
                    }
                    fallback = Some(edge_owner_in(b, e));
                }
            }
        }
        fallback
    }
}

impl ClassGeometry<IntersectObject> for IntersectObjects<'_> {
    fn classification_vertex_point(&self, o: IntersectObject) -> Option<Point3> {
        match o {
            IntersectObject::Topology(EntityRef::Vertex(v), side) => {
                self.brep(side).vertex(v).ok().map(|v| v.point)
            }
            _ => None,
        }
    }
    fn topology_zone_tol_3d(&self, o: IntersectObject) -> Option<f64> {
        match o {
            IntersectObject::Topology(EntityRef::Vertex(v), side) => {
                self.brep(side).vertex(v).ok().map(|v| v.tolerance)
            }
            IntersectObject::Topology(EntityRef::Edge(e), side) => {
                self.brep(side).edge(e).ok().map(|e| e.tolerance)
            }
            IntersectObject::Topology(EntityRef::Face(f), side) => {
                self.brep(side).face(f).ok().map(|f| f.tolerance)
            }
            _ => None,
        }
    }
    fn curve(&self, o: IntersectObject) -> Option<&Curve> {
        self.object_curve(o)
    }
    fn surface(&self, o: IntersectObject) -> Option<&Surface> {
        self.object_surface(o)
    }
    fn volume(&self, _o: IntersectObject) -> Option<&Volume> {
        None
    }
    fn point(&self, _o: IntersectObject) -> Option<Point3> {
        None
    }
    // the topology handles name entities of the B-rep of their side, so the face
    // queries of the interval classification (`SmFace::PointClassify`,
    // `FindVertexSector`, ...) reach them as upstream's pointers do
    fn topology_entity(&self, o: IntersectObject) -> Option<(&Brep, EntityRef)> {
        self.object_entity(o)
    }
    fn topology_handle(&self, e: EntityRef) -> Option<IntersectObject> {
        Some(IntersectObject::Topology(e, self.side))
    }
    fn topology_handle_in(&self, brep: &Brep, e: EntityRef) -> Option<IntersectObject> {
        // side `true` only for the other face's B-rep when it is a different one
        let side = !core::ptr::eq(brep, self.b);
        (!side || core::ptr::eq(brep, self.other)).then_some(IntersectObject::Topology(e, side))
    }
    fn brep_id(&self, brep: &Brep) -> Option<BrepId> {
        if core::ptr::eq(brep, self.b) {
            Some(BrepId::from_index(0))
        } else if core::ptr::eq(brep, self.other) {
            Some(BrepId::from_index(1))
        } else {
            None
        }
    }
    fn owner_entity(&self, owner: ObjectRef) -> Option<(&Brep, EntityRef)> {
        self.object_owner_entity(owner)
    }
    fn owner_of(&self, owner: ObjectRef) -> Option<ObjectRef> {
        self.object_owner_of(owner)
    }
}

/// [`IntersectObjects`] over the faces' B-reps lent mutably, for the curve
/// classifications' `ExtractGeometry`: its boundary point drops make the faces'
/// trimmed surface caches on the B-reps and keep them (`smsurf_GetSurfaceCache`, which
/// creates the faces' UV trim curves), as upstream does through its face pointers.
pub struct IntersectObjectsMut<'a> {
    /// The B-rep of this face.
    b: &'a mut Brep,
    /// The B-rep of the other face when it is a different one.
    other: Option<&'a mut Brep>,
    side: bool,
    curves_3d: &'a [Curve],
    uv1: &'a [Option<Curve>],
    uv2: &'a [Option<Curve>],
    /// Set when an edit lent a B-rep ([`ClassGeometryMut::topology_entity_mut`]).
    edited: bool,
}

impl<'a> IntersectObjectsMut<'a> {
    /// The objects of free 3D curves (`IntersectObject::Curve(i)` is `curves_3d[i]`)
    /// classified on a face of `b`, without UV curves.
    pub(crate) fn of_curves(b: &'a mut Brep, curves_3d: &'a [Curve]) -> Self {
        Self {
            b,
            other: None,
            side: false,
            curves_3d,
            uv1: &[],
            uv2: &[],
            edited: false,
        }
    }
}

impl IntersectObjectsMut<'_> {
    /// The shared view of the same objects.
    fn view(&self) -> IntersectObjects<'_> {
        let b: &Brep = self.b;
        IntersectObjects {
            b,
            other: self.other.as_deref().unwrap_or(b),
            side: self.side,
            curves_3d: self.curves_3d,
            uv1: self.uv1,
            uv2: self.uv2,
        }
    }
}

impl ClassGeometry<IntersectObject> for IntersectObjectsMut<'_> {
    fn classification_vertex_point(&self, o: IntersectObject) -> Option<Point3> {
        self.view().classification_vertex_point(o)
    }
    fn topology_zone_tol_3d(&self, o: IntersectObject) -> Option<f64> {
        self.view().topology_zone_tol_3d(o)
    }
    fn curve(&self, o: IntersectObject) -> Option<&Curve> {
        self.view().object_curve(o)
    }
    fn surface(&self, o: IntersectObject) -> Option<&Surface> {
        self.view().object_surface(o)
    }
    fn volume(&self, _o: IntersectObject) -> Option<&Volume> {
        None
    }
    fn point(&self, _o: IntersectObject) -> Option<Point3> {
        None
    }
    fn topology_entity(&self, o: IntersectObject) -> Option<(&Brep, EntityRef)> {
        self.view().object_entity(o)
    }
    fn topology_handle(&self, e: EntityRef) -> Option<IntersectObject> {
        self.view().topology_handle(e)
    }
    fn topology_handle_in(&self, brep: &Brep, e: EntityRef) -> Option<IntersectObject> {
        self.view().topology_handle_in(brep, e)
    }
    fn brep_id(&self, brep: &Brep) -> Option<BrepId> {
        self.view().brep_id(brep)
    }
    fn owner_entity(&self, owner: ObjectRef) -> Option<(&Brep, EntityRef)> {
        self.view().object_owner_entity(owner)
    }
    fn owner_of(&self, owner: ObjectRef) -> Option<ObjectRef> {
        self.view().object_owner_of(owner)
    }
}

impl ClassGeometryMut<IntersectObject> for IntersectObjectsMut<'_> {
    // the classification curves are the intersection's, which the drops do not edit
    fn curve_mut(&mut self, _o: IntersectObject) -> Option<&mut Curve> {
        None
    }
    fn topology_entity_mut(&mut self, o: IntersectObject) -> Option<(&mut Brep, EntityRef)> {
        self.edited = true;
        self.topology_entity_for_query(o)
    }
    fn topology_entity_for_query(&mut self, o: IntersectObject) -> Option<(&mut Brep, EntityRef)> {
        let IntersectObject::Topology(e, side) = o else {
            return None;
        };
        // side `true` is the other face's B-rep (this one when they are the same)
        let brep = match (side, self.other.as_deref_mut()) {
            (true, Some(other)) => other,
            _ => &mut *self.b,
        };
        Some((brep, e))
    }
}

impl qf2::CurveOnClassifyObjects<IntersectObject> for IntersectObjectsMut<'_> {
    fn face(&self, f: FaceId) -> IntersectObject {
        self.view().face(f)
    }
    fn vertex(&self, v: VertexId) -> IntersectObject {
        self.view().vertex(v)
    }
    fn edge(&self, e: EdgeId) -> IntersectObject {
        self.view().edge(e)
    }
    fn vertexuse(&self, vu: VertexuseId) -> IntersectObject {
        self.view().vertexuse(vu)
    }
    fn edgeuse(&self, eu: EdgeuseId) -> IntersectObject {
        self.view().edgeuse(eu)
    }
    fn edge_curve(&self, e: EdgeId) -> IntersectObject {
        self.view().edge_curve(e)
    }
    fn trim_curve(&self, eu: EdgeuseId) -> IntersectObject {
        self.view().trim_curve(eu)
    }
    fn face_surface(&self, f: FaceId) -> Option<IntersectObject> {
        self.view().face_surface(f)
    }
    fn loop_id(&self, tgt_loop: IntersectObject) -> Option<LoopId> {
        self.view().loop_id(tgt_loop)
    }
}

/// The classified face's B-rep: the other face's for side `true` when it is a
/// different one, else this face's.
impl qf2::FaceBrep for IntersectObjectsMut<'_> {
    fn brep(&self) -> &Brep {
        match (self.side, self.other.as_deref()) {
            (true, Some(other)) => other,
            _ => self.b,
        }
    }
}

impl qf2::CurveOnClassifyBrep<IntersectObject> for IntersectObjectsMut<'_> {
    fn brep_mut(&mut self) -> &mut Brep {
        match (self.side, self.other.as_deref_mut()) {
            (true, Some(other)) => other,
            _ => &mut *self.b,
        }
    }
}

/// Points at which [`cap_centre_within_tolerance`] measures a curve: the midpoints of
/// equal parameter steps, so no sample sits on a closed curve's joint.
const CAP_SAMPLES: u32 = 8;

/// The centre of the cap a crossing curve bounds, when the two surfaces stay within
/// `tol` of each other over the whole of it (not upstream; WR-79, #2412).
///
/// Near a contact the separation of the surfaces is to second order a quadratic `g`
/// whose zero set is the crossing curve. At a point of the curve the surfaces cross at
/// `theta` (`|grad g|`, the angle of their normals) and the curve bends with curvature
/// `kappa`; a closed level set of a quadratic is an ellipse, and the separation at its
/// centre is the geometric mean of `theta / (2 kappa)` at its two axis ends, so no larger
/// than that quotient's largest value along the curve. For a sphere of radius `R` cut
/// by a plane `gap` inside its tangent plane the quotient is `R sin(theta) / 2` over the
/// circle of radius `r = R sin(theta)`, which is `r^2 / (2 R)`, the cap height `gap` to
/// second order; for two spheres it is the sum of both caps.
///
/// When the quotient is within `tol` at every sample and the centre lies within `tol`
/// of both surfaces, the curve bounds a region where
/// the faces are coincident at that tolerance: at the B-rep's tolerance the contact is a
/// touch at the cap's centre, not a crossing. An edge on such a curve would join faces
/// that stay within tolerance of each other across a band `tol / theta` wide, far wider
/// than the cap, and the boolean cannot tell which side of it is which (#2412). The
/// centre is the curve's mean centre of curvature (the circle's own centre).
///
/// `None` as soon as one sample's quotient is above `tol`, or when the curve is straight,
/// cannot be evaluated or a surface point cannot be found there: the curve is then kept
/// as the intersector gave it. A surface's UV curve, when there is one, gives the guess
/// for the point's drop onto that surface.
///
/// # Errors
///
/// [`SolidError::Unported`] and a cancellation; every other failure is `None`.
fn cap_centre_within_tolerance(
    k: &Kernel,
    curve: &Curve,
    surfaces: [(&Surface, &Extent2d, Option<&Curve>, SideObject); 2],
    context: &mut SidedFaceServices<'_>,
    tol: f64,
) -> Result<Option<Point3>> {
    match cap_centre_samples(k, curve, surfaces, context, tol) {
        Ok(centre) => Ok(centre),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// The samples of [`cap_centre_within_tolerance`], with every failure an error.
fn cap_centre_samples(
    k: &Kernel,
    curve: &Curve,
    surfaces: [(&Surface, &Extent2d, Option<&Curve>, SideObject); 2],
    context: &mut SidedFaceServices<'_>,
    tol: f64,
) -> Result<Option<Point3>> {
    let ivl = curve.natural_interval();
    let mut centre = Vec3::new(0.0, 0.0, 0.0);
    for i in 0..CAP_SAMPLES {
        let s = (f64::from(i) + 0.5) / f64::from(CAP_SAMPLES);
        let d = curve.evaluate(k, ivl.min() + (ivl.max() - ivl.min()) * s, 2, false, false)?;
        let (Some(&point), Some(&d1), Some(&d2)) = (d.first(), d.get(1), d.get(2)) else {
            return Ok(None);
        };
        let speed2 = d1.length_squared();
        if speed2 <= EFF_ZERO {
            return Ok(None);
        }
        // the curvature vector, d2's part across the tangent over the squared speed
        let bend = (d2 - d1 * (d2.dot(d1) / speed2)) * (1.0 / speed2);
        let kappa = bend.length();
        if kappa <= EFF_ZERO {
            return Ok(None);
        }
        let mut normals = [Vec3::new(0.0, 0.0, 0.0); 2];
        for (&(surface, domain, uv_curve, handle), normal) in
            surfaces.iter().zip(normals.iter_mut())
        {
            let guess_uv = match uv_curve {
                Some(uv) => {
                    let uv_ivl = uv.natural_interval();
                    let p =
                        uv.evaluate_point(k, uv_ivl.min() + (uv_ivl.max() - uv_ivl.min()) * s)?;
                    Some(Point2::new(p.x, p.y))
                }
                None => None,
            };
            let options = DropPointOptions {
                guess_uv,
                ..DropPointOptions::default()
            };
            let drop = surface.drop_point_with_context(
                k,
                point,
                domain,
                &options,
                Some(handle),
                context,
            )?;
            if !drop.success {
                return Ok(None);
            }
            *normal = surface.evaluate_normal(k, drop.result_uv, Side::Left, Side::Left)?;
        }
        let [n1, n2] = normals;
        if n1.cross(n2).length() > 2.0 * kappa * tol {
            return Ok(None);
        }
        centre = centre + point + bend * (1.0 / (kappa * kappa));
    }
    // the cap's centre is a point of contact: within the tolerance of both surfaces (a
    // tangent curve, along which the surfaces do not cross, has its centre of curvature
    // far from them)
    let centre = centre * (1.0 / f64::from(CAP_SAMPLES));
    for &(surface, domain, _, handle) in &surfaces {
        let drop = surface.drop_point_with_context(
            k,
            centre,
            domain,
            &DropPointOptions::default(),
            Some(handle),
            context,
        )?;
        if !drop.success || drop.gap > tol {
            return Ok(None);
        }
    }
    Ok(Some(centre))
}

/// Not upstream (#15049): whether the crossing curve `crossing` of two faces' surfaces runs
/// beside their tangent curve `tangent` as the other edge of one contact, so that the two
/// are one contact at the tolerance `tol` and the crossing is no event.
///
/// Two surfaces tangent along a curve stay within the tolerance of each other across a
/// band about it, about `√(2ρτ)` wide for their relative radius of curvature `ρ`, and
/// a hair's overlap makes them cross again inside that band: the intersector then gives
/// the tangent curve and a crossing beside it, wherever the rounding of the surfaces puts
/// it (a cut whose profile has an arc running tangentially into a line, swept onto a face
/// that line sweeps onto, crossed it 9.4e-5 from the tangent curve, and the imprint failed).
/// Between two zeros of the surfaces' separation `g` a distance `D` apart, to second order
/// `g` is a quadratic, no larger than `θ D / 4` with `θ` the angle of the surfaces'
/// normals at the zeros (its slope there); where that is within `tol` the surfaces are
/// within the tolerance of each other all across the band, one contact, as the cap rule
/// reads a closed crossing ([`cap_centre_within_tolerance`]).
///
/// `D` is the curves' distance as wholes, proved on enclosures
/// ([`curve_runs_along`](crate::intersect::curve_class::p3::curve_runs_along)) at one and
/// a half times the largest distance of [`CAP_SAMPLES`] points of either from the other,
/// and at most a thousand times `tol` (the largest a local tolerance may be). `θ` is read
/// at the same samples of both curves, as the cap rule reads it, and at each sample the
/// band's middle (halfway to the other curve) must lie within `tol` of both surfaces
/// together, which a separation larger between the curves than the quadratic refuses.
/// These are readings, not an enclosure of the separation over the whole band (open). `false`
/// when a curve cannot be evaluated or a point dropped, or either reading fails.
///
/// # Errors
///
/// The unported and cancelled statuses of the evaluations and drops.
fn crossing_beside_tangent_contact(
    k: &Kernel,
    crossing: &Curve,
    tangent: &Curve,
    surfaces: &[(&Surface, Extent2d, SideObject); 2],
    context: &mut SidedFaceServices<'_>,
    tol: f64,
) -> Result<bool> {
    match crossing_beside_tangent_samples(k, crossing, tangent, surfaces, context, tol) {
        Ok(beside) => Ok(beside),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(false),
    }
}

/// The readings of [`crossing_beside_tangent_contact`], with every failure an error.
fn crossing_beside_tangent_samples(
    k: &Kernel,
    crossing: &Curve,
    tangent: &Curve,
    surfaces: &[(&Surface, Extent2d, SideObject); 2],
    context: &mut SidedFaceServices<'_>,
    tol: f64,
) -> Result<bool> {
    if tol.is_nan() || tol <= 0.0 {
        return Ok(false);
    }
    let mut apart: f64 = 0.0;
    let mut theta: f64 = 0.0;
    for (from, to) in [(crossing, tangent), (tangent, crossing)] {
        let ivl = from.natural_interval();
        let to_ivl = to.natural_interval();
        for i in 0..CAP_SAMPLES {
            let s = (f64::from(i) + 0.5) / f64::from(CAP_SAMPLES);
            let point = from.evaluate_point(k, ivl.min() + (ivl.max() - ivl.min()) * s)?;
            let near = to.drop_point(
                k,
                &to_ivl,
                point,
                None,
                0.0,
                None,
                crate::geom::global_solver::SolverOperation::Minimize,
            )?;
            if !near.success {
                return Ok(false);
            }
            apart = apart.max(near.distance);
            // the band's middle: the surfaces there within `tol` of each other (a point of
            // one within the sum of the two gaps of the other), so a separation that is not
            // quadratic across the band (larger between the curves than at them) refuses
            let mid = (point + to.evaluate_point(k, near.parameter)?) * 0.5;
            let mut band = 0.0;
            for &(surface, ref domain, handle) in surfaces {
                let drop = surface.drop_point_with_context(
                    k,
                    mid,
                    domain,
                    &DropPointOptions::default(),
                    Some(handle),
                    context,
                )?;
                if !drop.success {
                    return Ok(false);
                }
                band += drop.gap;
            }
            if band.is_nan() || band > tol {
                return Ok(false);
            }
            let mut normals = [Vec3::new(0.0, 0.0, 0.0); 2];
            for (&(surface, ref domain, handle), normal) in surfaces.iter().zip(normals.iter_mut())
            {
                let drop = surface.drop_point_with_context(
                    k,
                    point,
                    domain,
                    &DropPointOptions::default(),
                    Some(handle),
                    context,
                )?;
                if !drop.success {
                    return Ok(false);
                }
                *normal = surface.evaluate_normal(k, drop.result_uv, Side::Left, Side::Left)?;
            }
            let [n1, n2] = normals;
            theta = theta.max(n1.cross(n2).length());
        }
    }
    let reach = 1.5 * apart;
    // (a NaN reading refuses: every comparison below is false for it)
    let within = reach > 0.0 && reach <= 1000.0 * tol && theta * reach / 4.0 <= tol;
    if !within {
        return Ok(false);
    }
    crate::intersect::curve_class::p3::curve_runs_along(
        k,
        crossing,
        &crossing.natural_interval(),
        tangent,
        &tangent.natural_interval(),
        reach,
    )
}

/// Removes entry `ii` of each of the intersector's parallel lists that has one.
fn remove_intersection_entry(
    curves: &mut Vec<Curve>,
    uv1: &mut Vec<Option<Curve>>,
    uv2: &mut Vec<Option<Curve>>,
    types: &mut Vec<TsectCurveType>,
    ii: usize,
) {
    drop_entry(curves, ii);
    drop_entry(uv1, ii);
    drop_entry(uv2, ii);
    drop_entry(types, ii);
}

/// Drops entry `ii` of `list`, if it has one, keeping the others in order.
fn drop_entry<T>(list: &mut Vec<T>, ii: usize) {
    let mut at = 0;
    list.retain(|_| {
        let keep = at != ii;
        at += 1;
        keep
    });
}

/// `FaceIntersect`: the curves (and, when asked, points) where face `f` meets
/// `other`. Coincident surfaces (by `options.coincidence`, else
/// `SmSurface::CoincidenceCheck` within `approx_tol_3d`) give copies of both faces'
/// non-degenerate edge curves trimmed to their edges; otherwise the surfaces are
/// intersected (`GlobalSurfaceIntersect` over the face domains, angle tolerance
/// `crv_ang_tol_deg`). Each intersection curve is classified on both faces and the
/// pieces inside both are kept; touching points inside or on both faces are points.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a face
/// without surface; those of the intersection, copies and classifications;
/// [`SolidError::Unported`] (the curve classification constructor).
pub fn face_intersect(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    other: FaceId,
    approx_tol_3d: f64,
    crv_ang_tol_deg: f64,
    options: &FaceIntersectOptions,
) -> Result<FaceIntersection> {
    face_intersect_breps(
        k,
        FaceBreps::One(b),
        f,
        other,
        approx_tol_3d,
        crv_ang_tol_deg,
        options,
    )
}

/// The B-reps of the two faces of [`face_intersect_breps`]: one B-rep holding both,
/// or this face's and the other face's. They are lent mutably because the surface
/// intersection makes the faces' trimmed caches on them (`smsurf_GetSurfaceCache`,
/// which creates the faces' UV trim curves).
#[derive(Debug)]
pub enum FaceBreps<'a> {
    /// Both faces are of this B-rep.
    One(&'a mut Brep),
    /// This face's B-rep and the other face's.
    Two(&'a mut Brep, &'a mut Brep),
}

/// [`face_intersect`] of face `this.1` of B-rep `this.0` and face `other.1` of B-rep
/// `other.0` (upstream's faces reach their B-reps through their pointers). The
/// classification objects of the other face are of side `true` when the B-reps
/// differ (see [`IntersectObject`]); with one B-rep this is [`face_intersect`].
///
/// # Errors
///
/// Those of [`face_intersect`].
pub fn face_intersect_breps(
    k: &Kernel,
    breps: FaceBreps<'_>,
    f: FaceId,
    other: FaceId,
    approx_tol_3d: f64,
    crv_ang_tol_deg: f64,
    options: &FaceIntersectOptions,
) -> Result<FaceIntersection> {
    face_intersect_breps_cached(
        k,
        breps,
        f,
        other,
        approx_tol_3d,
        crv_ang_tol_deg,
        options,
        [None, None],
    )
}

/// What [`face_intersect_breps_cached`] learns of one B-rep's faces and keeps for its next
/// call on the same unchanged B-rep.
#[derive(Default)]
pub struct FaceIntersectCaches {
    /// The trimmed surface caches the surface intersection makes on the faces
    /// (`smsurf_GetSurfaceCache`; upstream keeps them on the surfaces).
    surfaces: FaceCaches,
    /// Not upstream: whether each face has a seam edge ([`qf2::face_has_seam`]), so that
    /// a face is scanned once for all the faces it meets, not once for each (#18705).
    seams: BTreeMap<FaceId, Option<bool>>,
}

impl core::fmt::Debug for FaceIntersectCaches {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("FaceIntersectCaches")
            .field("surfaces", &self.surfaces.len())
            .field("seams", &self.seams)
            .finish()
    }
}

impl FaceIntersectCaches {
    /// No caches.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Drops every cache: the B-rep they were made on may have changed.
    pub fn clear(&mut self) {
        self.surfaces.clear();
        self.seams.clear();
    }

    /// Whether face `f` of `b` has a seam edge, kept for the next ask.
    fn face_has_seam(&mut self, k: &Kernel, b: &Brep, f: FaceId) -> Option<bool> {
        *self
            .seams
            .entry(f)
            .or_insert_with(|| qf2::face_has_seam(k, b, f))
    }
}

/// Whether face `f` of `b` has a seam edge: from `caches` when they hold it, and kept
/// there when they are given.
fn cached_face_has_seam(
    k: &Kernel,
    caches: Option<&mut FaceIntersectCaches>,
    b: &Brep,
    f: FaceId,
) -> Option<bool> {
    match caches {
        Some(c) => c.face_has_seam(k, b, f),
        None => qf2::face_has_seam(k, b, f),
    }
}

/// [`face_intersect_breps`] keeping what it learns of the lent B-reps' faces in
/// `face_caches` (this face's B-rep's, then the other face's; the second is unused with
/// [`FaceBreps::One`]) for the next call on the same unchanged B-reps: the trimmed
/// surface caches the surface intersection makes, as upstream keeps each face's cache on
/// its surface, and whether each face has a seam edge. The caches must have been made on
/// the B-rep they are given with, and the B-rep must not have changed since.
///
/// # Errors
///
/// Those of [`face_intersect`].
#[allow(clippy::too_many_lines)] // one upstream routine
#[allow(clippy::too_many_arguments)]
pub fn face_intersect_breps_cached(
    k: &Kernel,
    breps: FaceBreps<'_>,
    f: FaceId,
    other: FaceId,
    approx_tol_3d: f64,
    crv_ang_tol_deg: f64,
    options: &FaceIntersectOptions,
    mut face_caches: [Option<&mut FaceIntersectCaches>; 2],
) -> Result<FaceIntersection> {
    let (this_brep, mut other_brep) = match breps {
        FaceBreps::One(b) => (b, None),
        FaceBreps::Two(b, ob) => (b, Some(ob)),
    };
    // the other face's objects name its own B-rep when it is not this one
    let other_side = other_brep.is_some();
    // read shared until the surface intersection lends the B-reps
    let b: &Brep = this_brep;
    let ob: &Brep = other_brep.as_deref().unwrap_or(b);
    let mut out = FaceIntersection {
        this_uv_curves: options.want_this_uv_curves.then(Vec::new),
        other_uv_curves: options.want_other_uv_curves.then(Vec::new),
        points_3d: options.want_points.then(Vec::new),
        this_classes: options.want_this_classes.then(Vec::new),
        other_classes: options.want_other_classes.then(Vec::new),
        ..FaceIntersection::default()
    };

    let use_surface_edges = [true, true];
    let ang_tol_rad = crv_ang_tol_deg * PI / 180.0;
    let other_zone_tol = face2::tolerance(ob, other)?;
    let this_zone_tol = face2::tolerance(b, f)?;
    let zone_tol = smos_max(this_zone_tol, other_zone_tol);

    let mut curves_3d: Vec<Curve> = Vec::new();
    let mut uv_curves1: Vec<Option<Curve>> = Vec::new();
    let mut uv_curves2: Vec<Option<Curve>> = Vec::new();
    let mut curve_types: Vec<TsectCurveType> = Vec::new();
    let mut curve_own_edges: Vec<Option<(usize, EdgeId)>> = Vec::new();
    // (not upstream, #13645) each edge copy's side and its edge's tolerance, as
    // `curve_own_edges`
    let mut curve_edge_tols: Vec<Option<(usize, f64)>> = Vec::new();

    let (are_coincident, coinc_dist) = if let Some(c) = options.coincidence {
        (c, 0.0)
    } else {
        // run the Coincidence checker
        coincidence_check(k, surface_of(b, f)?, surface_of(ob, other)?, approx_tol_3d)?
    };

    let mut have_curves = false;
    if are_coincident && coinc_dist < approx_tol_3d {
        have_curves = true;
        // (not upstream) an edge whose box lies apart from the other face's box lies inside
        // no part of it, and its classification on both faces keeps nothing: it is left out.
        // Upstream classifies every edge of each face on both, the other face's edges again
        // for each face it is paired with, so a 2D boolean of one face of n edges against m
        // small faces classified n·m curves, each against all n edges. A box that cannot be
        // computed, or holds nothing, rules nothing out.
        let reach = smos_max(approx_tol_3d, zone_tol);
        let face_box = |fb: &Brep, face: FaceId| {
            crate::query::face::p1::calculate_bounding_box(k, fb, face, false)
                .ok()
                .filter(|x| !x.has_negative_volume())
        };
        let boxes = [face_box(ob, other), face_box(b, f)];
        let distinct_faces = other_side || f != other;
        'faces: for (side_idx, ((fb, face), apart_from)) in
            [(b, f), (ob, other)].into_iter().zip(boxes).enumerate()
        {
            for e in face_edges(fb, face)? {
                if let Some(far) = &apart_from {
                    if edge_box(k, fb, e).is_some_and(|x| x.are_disjoint(far, reach)) {
                        continue;
                    }
                }
                let edge_crv = edge_curve(fb, e)?;
                if edge_crv.is_degenerate(k, EFF_ZERO, None)? {
                    continue;
                }
                let mut new_crv = match edge_crv.copy(k) {
                    Ok(c) => c,
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    Err(_) => {
                        have_curves = false;
                        break 'faces;
                    }
                };
                let mut interval = fb.edge(e)?.interval;
                // may snap sIvl by tol to existing knots (status ignored upstream, passed
                // on by the fork)
                new_crv.trim(k, &mut interval, TrimMode::Notify)?;
                curves_3d.push(new_crv);
                uv_curves1.push(None);
                uv_curves2.push(None);
                curve_types.push(TsectCurveType::RegionBoundary);
                curve_own_edges.push(distinct_faces.then_some((side_idx, e)));
                curve_edge_tols.push(distinct_faces.then_some((side_idx, edge::tolerance(fb, e)?)));
                k.work_counters.add_coincident_curve_classified();
            }
        }
    }

    // (not upstream) the curves are the faces' own edge curves, known to their tolerance;
    // an intersection curve is known as far as the two surfaces' angle fixes it
    let curves_are_edges = have_curves;
    let [this_native_support, other_native_support] = if curves_are_edges {
        [None, None]
    } else {
        [
            crate::surface::implicit::AnalyticSupport::of(surface_of(b, f)?),
            crate::surface::implicit::AnalyticSupport::of(surface_of(ob, other)?),
        ]
    };
    // (not upstream, #18705) whether each face has a seam edge, read once from the kept
    // caches (scanned once for each face while its B-rep is unchanged) and again only
    // after an edit of the B-reps
    let mut seams: Option<[Option<bool>; 2]> = None;
    if !have_curves {
        // the surfaces reach their faces' caches through the B-reps
        // (smsurf_GetSurfaceCache); exact evaluation copies, as the caches are made
        // on the B-reps meanwhile
        let mut surface = surface_of(b, f)?.clone_for_evaluation()?;
        let mut other_copy = surface_of(ob, other)?.clone_for_evaluation()?;
        // the copies reach their faces, whose tolerances (`GetFace()->GetTolerance()`,
        // read by the plane/plane intersector's boxes) were read above
        surface.set_owner_zone_tol_3d(Some(this_zone_tol));
        other_copy.set_owner_zone_tol_3d(Some(other_zone_tol));
        // a face intersected with itself intersects one surface object with itself
        // (the intersectors compare the two surfaces by identity)
        let other_surface = if !other_side && other == f {
            &surface
        } else {
            &other_copy
        };
        let (domain, other_domain) = (face2::uv_domain(b, f)?, face2::uv_domain(ob, other)?);
        let [this_caches, other_caches] = &mut face_caches;
        let taken = |slot: &mut Option<&mut FaceIntersectCaches>| {
            slot.as_deref_mut()
                .map(|c| core::mem::take(&mut c.surfaces))
                .unwrap_or_default()
        };
        let mut services = vec![BrepFaceServices::with_caches(this_brep, taken(this_caches))];
        if let Some(ob) = other_brep.as_deref_mut() {
            services.push(BrepFaceServices::with_caches(ob, taken(other_caches)));
        }
        let other_index = usize::from(other_side);
        let this_handle = SideObject(0, CacheObject::Surface(f));
        let other_handle = SideObject(other_index, CacheObject::Surface(other));
        let mut sided = SidedFaceServices(services);
        let step: Result<()> = (|| {
            let r = surface.global_surface_intersect_with_context(
                k,
                [Some(this_handle), Some(other_handle)],
                &mut sided,
                &domain,
                other_surface,
                &other_domain,
                use_surface_edges,
                Some(approx_tol_3d),
                Some(ang_tol_rad),
            )?;
            curves_3d = r.curves_3d;
            uv_curves1 = r.surface1_uv_curves;
            uv_curves2 = r.surface2_uv_curves;
            curve_types = r.curve_types;
            curve_own_edges.clear();
            curve_edge_tols.clear();

            // A crossing curve that bounds a cap within the tolerance is a touch at the
            // B-rep's tolerance (not upstream; WR-79, #2412): it becomes the touching point at
            // the cap's centre, once for all the pieces of one cap.
            let mut caps: Vec<Point3> = Vec::new();
            let mut ii = 0;
            while ii < curves_3d.len() {
                let touching = curve_types.get(ii) == Some(&TsectCurveType::Touching);
                let cap = match curves_3d.get(ii) {
                    Some(curve) if !touching => cap_centre_within_tolerance(
                        k,
                        curve,
                        [
                            (
                                &surface,
                                &domain,
                                uv_curves1.get(ii).and_then(Option::as_ref),
                                this_handle,
                            ),
                            (
                                other_surface,
                                &other_domain,
                                uv_curves2.get(ii).and_then(Option::as_ref),
                                other_handle,
                            ),
                        ],
                        &mut sided,
                        approx_tol_3d,
                    )?,
                    _ => None,
                };
                let Some(centre) = cap else {
                    ii += 1;
                    continue;
                };
                if caps.iter().any(|c| c.distance(centre) <= approx_tol_3d) {
                    // another piece of a cap already made a point
                    remove_intersection_entry(
                        &mut curves_3d,
                        &mut uv_curves1,
                        &mut uv_curves2,
                        &mut curve_types,
                        ii,
                    );
                    continue;
                }
                caps.push(centre);
                let point = BSplineCurve::create_degenerate_curve(3, centre)?;
                if let Some(slot) = curves_3d.get_mut(ii) {
                    *slot = Curve::from(point);
                }
                for uv in [&mut uv_curves1, &mut uv_curves2] {
                    if let Some(slot) = uv.get_mut(ii) {
                        *slot = None;
                    }
                }
                if let Some(slot) = curve_types.get_mut(ii) {
                    *slot = TsectCurveType::Touching;
                }
                ii += 1;
            }

            // (not upstream, #15049) a crossing beside a tangent curve of the same contact goes
            let surfaces = [
                (&surface, domain, this_handle),
                (other_surface, other_domain, other_handle),
            ];
            let mut ii = 0;
            while ii < curves_3d.len() {
                let crossing = matches!(
                    curve_types.get(ii),
                    Some(TsectCurveType::Crossing | TsectCurveType::NearTangent)
                );
                let mut beside = false;
                if crossing {
                    for (jj, keep) in curves_3d.iter().enumerate() {
                        if jj == ii || curve_types.get(jj) != Some(&TsectCurveType::Tangent) {
                            continue;
                        }
                        let Some(drop) = curves_3d.get(ii) else {
                            break;
                        };
                        if crossing_beside_tangent_contact(
                            k, drop, keep, &surfaces, &mut sided, zone_tol,
                        )? {
                            beside = true;
                            break;
                        }
                    }
                }
                if beside {
                    remove_intersection_entry(
                        &mut curves_3d,
                        &mut uv_curves1,
                        &mut uv_curves2,
                        &mut curve_types,
                        ii,
                    );
                    continue;
                }
                ii += 1;
            }
            Ok(())
        })();
        // hand the caches back for the next call
        for (service, slot) in sided.0.into_iter().zip(face_caches.iter_mut()) {
            if let Some(slot) = slot.as_deref_mut() {
                slot.surfaces = service.into_caches();
            }
        }
        step?;
    }
    for (ii, curve) in curves_3d.iter().enumerate() {
        let curve_type = curve_types
            .get(ii)
            .copied()
            .ok_or_else(|| null("FaceIntersect: fewer curve types than curves"))?;
        if curve_type == TsectCurveType::Touching {
            let Some(points) = out.points_3d.as_mut() else {
                continue;
            };
            // status ignored upstream, passed on by the fork
            let point = curve.evaluate_point(k, 0.5)?;
            // `Point3DClassify` on both faces, in place on their own B-reps
            let pct1 = point_3d_classify(k, this_brep, f, point, this_zone_tol)?;
            let ob = other_brep.as_deref_mut().unwrap_or(&mut *this_brep);
            let pct2 = point_3d_classify(k, ob, other, point, other_zone_tol)?;
            let on = |t: PointClassType| {
                matches!(
                    t,
                    PointClassType::Face | PointClassType::Edge | PointClassType::Vertex
                )
            };
            if on(pct1) && on(pct2) {
                points.push(point);
            }
            continue;
        }

        let uv1 = uv_curves1
            .get(ii)
            .and_then(Option::as_ref)
            .map(|_| IntersectObject::UvCurve(ii, false));
        let uv2 = uv_curves2
            .get(ii)
            .and_then(Option::as_ref)
            .map(|_| IntersectObject::UvCurve(ii, true));
        let ivl = curve.natural_interval();
        let mut cc1 = curve_classification(k, IntersectObject::Curve(ii), &ivl, uv1, zone_tol)?;
        let mut cc2 = curve_classification(k, IntersectObject::Curve(ii), &ivl, uv2, zone_tol)?;
        // (not upstream, #13645) a tolerant edge copied from one face lies off the other
        // face's surface as far as its tolerance allows: it meets that face's edges within
        // both edges' tolerances, as two edges do, or its crossings there are missed
        if let Some((side, tol)) = curve_edge_tols.get(ii).copied().flatten() {
            if side == 1 {
                cc1.set_source_edge_zone(Some(tol));
            } else {
                cc2.set_source_edge_zone(Some(tol));
            }
        }
        if seams.is_none() {
            // the other face's caches are its own B-rep's, or this one's for one B-rep
            let [this_caches, other_caches] = &mut face_caches;
            let this_seam = cached_face_has_seam(k, this_caches.as_deref_mut(), this_brep, f);
            let other_seam = match other_brep.as_deref() {
                Some(ob) => cached_face_has_seam(k, other_caches.as_deref_mut(), ob, other),
                None => cached_face_has_seam(k, this_caches.as_deref_mut(), this_brep, other),
            };
            seams = Some([this_seam, other_seam]);
        }
        let face_seams = seams.unwrap_or([None, None]);
        if !curves_are_edges {
            if let Some(support) = other_native_support {
                cc1.set_native_foreign_support(
                    IntersectObject::Topology(EntityRef::Face(f), false),
                    support,
                    other_zone_tol,
                );
            }
            if let Some(support) = this_native_support {
                cc2.set_native_foreign_support(
                    IntersectObject::Topology(EntityRef::Face(other), other_side),
                    support,
                    this_zone_tol,
                );
            }
            let reach = intersection_curve_reach(
                k,
                [
                    (&*this_brep, f),
                    (other_brep.as_deref().unwrap_or(this_brep), other),
                ],
                curve,
                &ivl,
                xsect_tol3d(k, zone_tol),
                face_seams,
            )?;
            cc1.set_source_reach(reach);
            cc2.set_source_reach(reach);
        }

        // the classifications' lazy face queries (UV trim curves, gap caches, tolerance
        // growth) edit the faces' own B-reps, as upstream's; they are queries, so the
        // kept face caches stay
        let mut objects = IntersectObjectsMut {
            b: &mut *this_brep,
            other: other_brep.as_deref_mut(),
            side: false,
            curves_3d: &curves_3d,
            uv1: &uv_curves1,
            uv2: &uv_curves2,
            edited: false,
        };
        // (WR-647) each classification names the other face, whose surface with the
        // classifying face's neighbours across an edge decides a tangency on that edge
        cc1.set_tangency_partner(Some(IntersectObject::Topology(
            EntityRef::Face(other),
            other_side,
        )));
        cc2.set_tangency_partner(Some(IntersectObject::Topology(EntityRef::Face(f), false)));
        let own_edge_0 = curve_own_edges
            .get(ii)
            .copied()
            .flatten()
            .and_then(|(s, e)| (s == 0).then_some(e));
        let own_edge_1 = curve_own_edges
            .get(ii)
            .copied()
            .flatten()
            .and_then(|(s, e)| (s == 1).then_some(e));
        qf2::curve_on_classify_mut_with_seams_and_own_edge(
            k,
            f,
            &mut objects,
            true,
            &mut cc1,
            false,
            false,
            true,
            face_seams[0],
            own_edge_0,
        )?;
        objects.side = other_side;
        qf2::curve_on_classify_mut_with_seams_and_own_edge(
            k,
            other,
            &mut objects,
            true,
            &mut cc2,
            false,
            false,
            true,
            face_seams[1],
            own_edge_1,
        )?;

        let extract = ExtractOptions {
            uv_curves1: true,
            uv_curves2: true,
            points_3d: true,
        };
        // the point drops of `Homogenize` make the faces' trimmed caches on their
        // B-reps (smsurf_GetSurfaceCache); keep `tangency_partner` live across
        // `extract_geometry_mut` so homogenization (`fix_end_point_class` /
        // `change_edge_point_class_to_near_vertex`) can evaluate the local surface
        // crossing reach at poles.
        let ex = {
            let mut objects = IntersectObjectsMut {
                b: &mut *this_brep,
                other: other_brep.as_deref_mut(),
                side: false,
                curves_3d: &curves_3d,
                uv1: &uv_curves1,
                uv2: &uv_curves2,
                edited: false,
            };
            let ex = cc1.extract_geometry_mut(k, &mut objects, &mut cc2, extract);
            // an edit of the B-reps (not a query) may change what the kept face
            // caches were made from
            if objects.edited {
                for slot in face_caches.iter_mut().flatten() {
                    slot.clear();
                }
                seams = None;
            }
            ex?
        };
        cc1.set_tangency_partner(None);
        cc2.set_tangency_partner(None);
        let found = !ex.curves_3d.is_empty();
        out.curves_3d.extend(ex.curves_3d);
        if let Some(v) = out.this_uv_curves.as_mut() {
            v.extend(ex.uv_curves1.into_iter().map(Some));
        }
        if let Some(v) = out.other_uv_curves.as_mut() {
            v.extend(ex.uv_curves2.into_iter().map(Some));
        }
        if let Some(v) = out.points_3d.as_mut() {
            v.extend(ex.points_3d);
        }
        if found {
            if let Some(v) = out.this_classes.as_mut() {
                v.push(cc1);
            }
            if let Some(v) = out.other_classes.as_mut() {
                v.push(cc2);
            }
        }
    }

    // The classifications refer to these curves by index, so they are returned whenever
    // classifications are requested too (upstream keeps them alive through the
    // classifications; `pOptCC3DCrvs` is then only the caller's cleanup list).
    if options.want_cc_curves || options.want_this_classes || options.want_other_classes {
        out.cc_curves_3d = Some(curves_3d);
        out.cc_this_uv_curves = Some(uv_curves1);
        out.cc_other_uv_curves = Some(uv_curves2);
    }
    Ok(out)
}

/// The axis aligned box of edge `e`'s curve over its interval, grown by the edge's tolerance;
/// `None` when it cannot be computed or holds nothing.
fn edge_box(k: &Kernel, b: &Brep, e: EdgeId) -> Option<Extent3d> {
    let request = crate::nurbs::b_spline_curve::p2::BoundingBoxRequest {
        normal: true,
        pseudo: false,
        polar: false,
    };
    let mut x = crate::query::edge::calculate_bounding_box(k, b, e, request, false)
        .ok()?
        .normal
        .filter(|x| !x.has_negative_volume())?;
    x.expand_absolute(edge::tolerance(b, e).ok()?);
    Some(x)
}
