// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::self_intersection` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::query::self_intersection::*;
pub(crate) use ::solidcore_brep4::query::self_intersection::*;

use crate::curve::curve::Curve;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::geom::vector2d::Point2;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::nurbs::knots::Side;
use crate::query::api_queries::{face_bounding_box, face_classify_uv};
use crate::query::edge as query_edge;
use crate::query::face::p1::linear_face_surface_box;
use crate::surface::surface::p11::LocalSurfaceIntersectOptions;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p6::COINCIDENT_TANGENT_SINE;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::face;
use crate::topology::face::p3::{
    face_intersect_breps_cached, FaceBreps, FaceIntersectCaches, FaceIntersectOptions,
};
use crate::topology::{Brep, EdgeId, FaceId};
use crate::Result;

/// Probes `brep` within `options` for two non-edge-adjacent faces that cross transversely
/// strictly inside both trimmed faces.
///
/// Returns `Ok(Some(..))` for the first crossing found in deterministic ascending `(face_a,
/// face_b)` order (prioritizing pairs whose overlap meets `options.focus_boxes`), or
/// `Ok(None)` when none is found within the budget. Never returns an error for a single pair's
/// unsupported surface kind or failed solve: only cancellation / fuel exhaustion propagates.
///
/// # Errors
///
/// [`crate::SolidError::Cancelled`] or [`crate::SolidError::OutOfFuel`] when stopped.
pub fn find_non_adjacent_crossing(
    k: &Kernel,
    brep: &mut Brep,
    options: &SelfIntersectionProbeOptions,
) -> Result<Option<FaceSelfIntersection>> {
    if options.max_pair_tests == 0 {
        return Ok(None);
    }

    let mut face_ids: Vec<FaceId> = brep
        .face_list()
        .iter()
        .copied()
        .filter(|f| options.max_face_slot.is_none_or(|limit| f.index() < limit))
        .collect();
    face_ids.sort_unstable();
    face_ids.dedup();
    if face_ids.len() < 2 {
        return Ok(None);
    }

    let mut entries = Vec::new();
    for f in face_ids {
        k.check_cancelled(OP)?;
        let has_surface = match face::surface(brep, f) {
            Ok(s) => s.is_some(),
            Err(e) if e.is_cancelled() => return Err(e),
            Err(_) => false,
        };
        if !has_surface {
            continue;
        }
        let bbox = match probe_face_box(k, brep, f) {
            Ok(bb) if is_finite_extent(&bb) => bb,
            Err(e) if e.is_cancelled() => return Err(e),
            Ok(_) | Err(_) => continue,
        };
        let mut edges = match face::p4::edges(brep, f, None, false, None) {
            Ok(es) => es,
            Err(e) if e.is_cancelled() => return Err(e),
            Err(_) => continue,
        };
        edges.sort_unstable();
        edges.dedup();
        entries.push(FaceEntry {
            face: f,
            bbox,
            edges,
        });
    }
    if entries.len() < 2 {
        return Ok(None);
    }

    let candidates = collect_candidate_pairs(k, &entries, options)?;
    let body_tol = brep_zone_tol_3d(k, brep, SmallTopoType::NormalSize);
    let mut fi_caches = FaceIntersectCaches::new();

    for (idx_a, idx_b) in candidates {
        k.check_cancelled(OP)?;
        let (Some(ea), Some(eb)) = (entries.get(idx_a), entries.get(idx_b)) else {
            continue;
        };
        match pair_transverse_crossing(k, brep, &mut fi_caches, ea, eb, body_tol) {
            Ok(Some(at)) => {
                return Ok(Some(FaceSelfIntersection {
                    face_a: ea.face,
                    face_b: eb.face,
                    at,
                }));
            }
            Err(e) if e.is_cancelled() => return Err(e),
            Ok(None) | Err(_) => {}
        }
    }

    Ok(None)
}

/// Tests whether two non-adjacent faces cross transversely strictly inside both trimmed faces.
fn pair_transverse_crossing(
    k: &Kernel,
    brep: &mut Brep,
    fi_caches: &mut FaceIntersectCaches,
    ea: &FaceEntry,
    eb: &FaceEntry,
    body_tol: f64,
) -> Result<Option<Point3>> {
    let (Some(s1_ref), Some(s2_ref)) =
        (face::surface(brep, ea.face)?, face::surface(brep, eb.face)?)
    else {
        return Ok(None);
    };
    let s1 = s1_ref.clone_for_evaluation_keeping_definition()?;
    let s2 = s2_ref.clone_for_evaluation_keeping_definition()?;
    let dom1 = face::uv_domain(brep, ea.face)?;
    let dom2 = face::uv_domain(brep, eb.face)?;
    if !is_finite_extent2(&dom1) || !is_finite_extent2(&dom2) {
        return Ok(None);
    }

    let tol1 = face::tolerance(brep, ea.face)?.max(body_tol);
    let tol2 = face::tolerance(brep, eb.face)?.max(body_tol);
    let approx_tol = tol1.max(tol2);
    if !(approx_tol.is_finite() && approx_tol > 0.0) {
        return Ok(None);
    }

    let opts = FaceIntersectOptions {
        want_this_uv_curves: true,
        want_other_uv_curves: true,
        coincidence: None,
        ..FaceIntersectOptions::default()
    };
    let fi = match face_intersect_breps_cached(
        k,
        FaceBreps::One(brep),
        ea.face,
        eb.face,
        approx_tol,
        DEFAULT_CRV_ANG_TOL_DEG,
        &opts,
        [Some(fi_caches), None],
    ) {
        Ok(r) => r,
        Err(e) if e.is_cancelled() => return Err(e),
        Err(_) => return Ok(None),
    };
    for (idx, curve) in fi.curves_3d.iter().enumerate() {
        let uv1_curve = fi
            .this_uv_curves
            .as_ref()
            .and_then(|v| v.get(idx))
            .and_then(Option::as_ref);
        let uv2_curve = fi
            .other_uv_curves
            .as_ref()
            .and_then(|v| v.get(idx))
            .and_then(Option::as_ref);
        if let Some(at) = verify_curve_crossing(
            k,
            brep,
            ea,
            eb,
            &s1,
            &dom1,
            &s2,
            &dom2,
            curve,
            uv1_curve,
            uv2_curve,
            approx_tol,
            &SAMPLE_FRACTIONS,
        )? {
            return Ok(Some(at));
        }
    }

    Ok(None)
}
