// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::operand_tolerances` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::boolean::operand_tolerances::*;
use crate::methods::*;

use std::collections::BTreeMap;

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::RadialSupport;
use crate::curve::from_parameters::zone_tolerance;
use crate::error::Result;
use crate::geom::certified::{distance, next_up, UNDERFLOW_ROOT};
use crate::geom::extent3d::Extent3d;
use crate::geom::tol::{
    coincidence_reach_3d, coincidence_tol_3d, size_estimate_to_zone_tol_3d, zone_reach_3d,
    GAP_REMEASURE_ULPS, UNINIT_TOL, USE_DEFAULT, ZONE_TOL_3D,
};
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::nurbs::math::gamma;
use crate::query::brep::{calculate_bounding_box, BoundingBoxOptions};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p3::brep_copy;
use crate::topology::brep::p5::combine_coincident_vertices;
use crate::topology::brep::validation::spatial::SpatialIndex;
use crate::topology::brep::validation::{check_brep, update_tolerances_after_boolean, CheckLevel};
use crate::topology::face::p3::set_tolerance as face_set_tolerance;
use crate::topology::{edge, vertex, Brep, EdgeId};

fn resolve_distinct_corner_feet(k: &mut Kernel, a: &mut Brep, b: &mut Brep) -> Result<()> {
    let zone = a.tolerance().min(b.tolerance());
    let first = distinct_corner_feet(k, a, &Balls::of(b)?, zone)?;
    let second = distinct_corner_feet(k, b, &Balls::of(a)?, zone)?;
    let planes = distinct_parallel_planes(k, a, b)?;
    tighten_for_clearance(k, a, b, first.min(second).min(planes))
}

/// Both operands must validate at their resulting zones before either is changed.
/// An operand already within the clearance budget keeps its tolerances.
fn tighten_for_clearance(k: &mut Kernel, a: &mut Brep, b: &mut Brep, clearance: f64) -> Result<()> {
    let need = zone_tolerance(FEATURE_MARGIN * clearance);
    let refine_a = need < a.tolerance();
    let refine_b = need < b.tolerance();
    if need > 0.0
        && (refine_a || refine_b)
        && valid_at_zone(k, a, need)?
        && valid_at_zone(k, b, need)?
    {
        if refine_a {
            tightened(k, a, need)?;
        }
        if refine_b {
            tightened(k, b, need)?;
        }
    }
    Ok(())
}

fn valid_at_zone(k: &mut Kernel, body: &Brep, zone: f64) -> Result<bool> {
    let mut trial = brep_copy(k, body)?;
    if zone < trial.tolerance() {
        tightened(k, &mut trial, zone)?;
    }
    match check_brep(k, &mut trial, CheckLevel::Level2) {
        Ok(c) => Ok(c.is_valid()),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(false),
    }
}

/// `a` and `b`, the operands of a boolean, made to agree on what each one's tolerance resolves:
/// on the whole body's tolerance where the two are far apart ([`tightened_to_finer`]), where
/// distinct boundaries require a finer imprint ([`tighten_for_clearance`]), then at a vertex
/// whose tolerance holds a whole edge of the other body ([`squeezed_into_balls`]).
///
/// # Errors
/// Those of the topology walks, tolerance checks and squeezes.
pub fn matched_tolerances(k: &mut Kernel, a: &mut Brep, b: &mut Brep) -> Result<()> {
    tightened_to_finer(k, a, b)?;
    resolve_distinct_corner_feet(k, a, b)?;
    let rim_clearance = distinct_circular_rims(k, a, b)?;
    tighten_for_clearance(k, a, b, rim_clearance)?;
    squeezed_into_balls(k, b, a)?;
    squeezed_into_balls(k, a, b)
}

/// `a` and `b`, the operands of a boolean, made to agree on a tolerance that resolves the finer
/// one's features, where the coarser one allows it. When the coarser operand's tolerance is
/// over [`FEATURE_MARGIN`] of the finer operand's shortest edge (or the finer one's own
/// tolerance, if larger), every tolerance of the coarser one over that is set to it and then
/// each edge and vertex is grown back to what its own gaps need
/// ([`update_tolerances_after_boolean`]); a copy so set must pass the full check first. A
/// coarse operand whose geometry meets the finer tolerance (most of it does: a file states one
/// round number for everything) keeps its gaps covered where it has them and resolves the
/// finer operand's features everywhere else, so nothing of either is lost. Otherwise both stay
/// as they came, as before.
///
/// # Errors
/// Those of the edge walk, the copy and the tolerance updates; a cancellation or an unported
/// test in the check. A check that fails otherwise leaves the operands as they came.
fn tightened_to_finer(k: &mut Kernel, a: &mut Brep, b: &mut Brep) -> Result<()> {
    let (coarse, fine) = match a.tolerance().partial_cmp(&b.tolerance()) {
        Some(core::cmp::Ordering::Greater) => (a, b),
        Some(core::cmp::Ordering::Less) => (b, a),
        _ => return Ok(()),
    };
    // (the kernel holds a zone tolerance, half the intersection tolerance a record and a file
    // state)
    let need = zone_tolerance(FEATURE_MARGIN * shortest_edge(fine)?).max(fine.tolerance());
    if need.partial_cmp(&coarse.tolerance()) != Some(core::cmp::Ordering::Less) {
        return Ok(());
    }
    if valid_at_zone(k, coarse, need)? {
        tightened(k, coarse, need)?;
    }
    Ok(())
}

/// Retry helper for [`crate::boolean::api_brep`]: after a boolean is refused with
/// [`crate::error::boolean::BooleanFailure::FaceLoopsTouch`], tighten the coarser operand to
/// the finer operand's sub-default zone tolerance when the coarser operand validates at that
/// zone. Returns `true` when the coarser operand's tolerance was strictly lowered.
///
/// Keeping [`tightened_to_finer`] at `main`'s `FEATURE_MARGIN * shortest_edge` on the first try
/// leaves ordinary joins of fine-tolerance STEP parts across nanometre/micron gaps untouched,
/// while letting sub-default operands whose loops touch at the default zone succeed on retry
/// regardless of operand order.
///
/// # Errors
/// Those of [`valid_at_zone`] and [`tightened`].
pub fn tighten_coarse_to_sub_default_finer(
    k: &mut Kernel,
    a: &mut Brep,
    b: &mut Brep,
) -> Result<bool> {
    if !has_sub_default_finer(a, b) {
        return Ok(false);
    }
    let (coarse, fine) = match a.tolerance().partial_cmp(&b.tolerance()) {
        Some(core::cmp::Ordering::Greater) => (a, b),
        Some(core::cmp::Ordering::Less) => (b, a),
        _ => return Ok(false),
    };
    let before = coarse.tolerance();
    let need = fine.tolerance();
    if valid_at_zone(k, coarse, need)? {
        tightened(k, coarse, need)?;
        return Ok(coarse.tolerance() < before);
    }
    Ok(false)
}

/// The edges of `into` that lie wholly within the tolerance of a vertex of `other`, each
/// squeezed into one vertex (`CombineCoincidentVertices`, as the healer squeezes a short edge),
/// and then every edge and vertex of `into` grown to what its own gaps need
/// ([`update_tolerances_after_boolean`]); the squeezed operand is kept only when every squeeze
/// was made and it passes the full check, else `into` stays as it came
/// ([`Brep::with_rollback_untouched`]). A vertex's tolerance says its exact point lies anywhere
/// in its ball, so an edge whose ends and curve all lie in that ball is one point at the
/// result's tolerance. Left in, the boolean pairs the vertex with both of the edge's ends, and
/// the grown tolerance of either pair reaches the edge's other end, a vertex it does not bound,
/// so the imprint refuses. A part read from a file whose corner carries a tolerance that covers
/// its gap (an imported chamfer corner 0.11 um off its edges, re-centred and covered by
/// repair), cut with a body whose own corner there has an edge 0.16 um long, is the case.
///
/// # Errors
/// Those of the entity walks and the snapshot; a cancellation or an unported step in the curve
/// boxes, the squeeze, the tolerance update or the check. Any other failure of those leaves
/// `into` as it came.
fn squeezed_into_balls(k: &mut Kernel, into: &mut Brep, other: &Brep) -> Result<()> {
    let balls = Balls::of(other)?;
    if edge_in_a_ball(k, into, &balls)?.is_none() {
        return Ok(());
    }
    let outcome = into.with_rollback_untouched(
        |b| {
            if !squeeze_edges_in_balls(k, b, &balls)? {
                return Ok(false);
            }
            match check_brep(k, b, CheckLevel::Level2) {
                Ok(c) => Ok(c.is_valid()),
                Err(e) if e.is_unported_or_cancelled() => Err(e),
                Err(_) => Ok(false),
            }
        },
        |kept| matches!(kept, Ok(true)),
    );
    match outcome {
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Ok(_) | Err(_) => Ok(()),
    }
}

/// Squeezes each edge of `b` lying in one of `balls` ([`edge_in_a_ball`]), one at a time, since
/// a squeeze deletes the edge and one of its vertices, and then grows every edge and vertex of
/// `b` to what its own gaps need. False, with the squeezes made so far, when a squeeze leaves
/// its edge in place (the edge is then no piece of one point, and `b` is not taken).
///
/// # Errors
/// Those of [`edge_in_a_ball`], the squeeze and the tolerance update.
fn squeeze_edges_in_balls(k: &mut Kernel, b: &mut Brep, balls: &Balls) -> Result<bool> {
    // each squeeze deletes an edge, so there are at most as many as edges
    let most = b.edges().ids().count();
    let mut squeezed = 0usize;
    while let Some(e) = edge_in_a_ball(k, b, balls)? {
        let (Some(s), Some(t)) = (edge::start_vertex(b, e)?, edge::end_vertex(b, e)?) else {
            return Ok(false);
        };
        let mut deleted = None;
        combine_coincident_vertices(k, b, s, t, &mut deleted)?;
        squeezed += 1;
        if deleted != Some(e) || squeezed > most {
            return Ok(false);
        }
    }
    if squeezed > 0 {
        update_tolerances_after_boolean(k, b)?;
    }
    Ok(true)
}

/// `a` and `b`, the operands of a boolean of a part smaller than [`NORMAL_SIZE`] across, read
/// at the zone tolerance SMLib gives a model of that size (tangency-labs/solidcore#3528). A
/// fixed 1e-5 would make one of faces a hundredth of a 0.0015 part apart, and lose the slivers
/// between them. An operand coarser than that is tightened to it as [`matched_tolerances`]
/// tightens one, its copy checked first, and keeps the size as its model size estimate. Parts
/// of normal size or larger are untouched. It is for the operands a caller hands a boolean (the
/// bodies of a model), not for the pieces an operation booleans together inside itself, which
/// keep the tolerance of the body they are pieces of; [`matched_tolerances`] follows it.
///
/// # Errors
/// Those of the boxes, the entity walks, the copy and the tolerance updates; a cancellation or
/// an unported test in the check.
pub fn sized_tolerances(k: &mut Kernel, a: &mut Brep, b: &mut Brep) -> Result<()> {
    let Some(size) = small_joint_size(k, a, b)? else {
        return Ok(());
    };
    for body in [a, b] {
        sized_operand(k, body, size)?;
    }
    Ok(())
}

/// Size a default operand to the joint model when its peer already carries a
/// finer model-size tolerance. The peer keeps its own estimate and tolerances.
pub(super) fn size_default_peer(k: &mut Kernel, a: &mut Brep, b: &mut Brep) -> Result<()> {
    let defaults = |body: &Brep| {
        body.tolerance() == ZONE_TOL_3D && body.this_model_size_estimate(k, false) == USE_DEFAULT
    };
    let (sized, peer) = match (defaults(a), defaults(b)) {
        (true, false) => (b, a),
        (false, true) => (a, b),
        _ => return Ok(()),
    };
    let estimate = sized.this_model_size_estimate(k, false);
    if !(estimate > 0.0
        && estimate < NORMAL_SIZE
        && sized.tolerance() == size_estimate_to_zone_tol_3d(estimate))
    {
        return Ok(());
    }
    if let Some(joint) = small_joint_size(k, sized, peer)? {
        sized_operand(k, peer, joint.max(estimate))?;
    }
    Ok(())
}

fn sized_operand(k: &mut Kernel, body: &mut Brep, size: f64) -> Result<()> {
    let need = size_estimate_to_zone_tol_3d(size);
    if need.partial_cmp(&body.tolerance()) != Some(core::cmp::Ordering::Less) {
        return Ok(());
    }
    let mut trial = brep_copy(k, body)?;
    trial.set_this_model_size_estimate(size);
    tightened(k, &mut trial, need)?;
    let valid = match check_brep(k, &mut trial, CheckLevel::Level2) {
        Ok(c) => c.is_valid(),
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => false,
    };
    if valid {
        body.set_this_model_size_estimate(size);
        tightened(k, body, need)?;
    }
    Ok(())
}
