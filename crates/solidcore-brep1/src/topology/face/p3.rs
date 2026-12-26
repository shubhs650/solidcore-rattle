// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::topology::face::p3::*;
pub(crate) use ::solidcore_geometry4::topology::face::p3::*;
pub(crate) use ::solidcore_geometry6::topology::face::p3::*;
pub(crate) use ::solidcore_geometry7::topology::face::p3::*;
pub(crate) use ::solidcore_geometry8::topology::face::p3::*;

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
use crate::heal::face_props::LoopObject;
use crate::intersect::curve_class::p1::{CurveClassification, SourceReach};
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
