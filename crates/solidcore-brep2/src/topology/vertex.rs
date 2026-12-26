// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::vertex` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::topology::vertex::*;
pub(crate) use ::solidcore_geometry4::topology::vertex::*;
pub(crate) use ::solidcore_geometry6::topology::vertex::*;
pub(crate) use ::solidcore_geometry8::topology::vertex::*;
pub(crate) use ::solidcore_brep1::topology::vertex::*;
use crate::methods::*;


use crate::curve::curve::{Curve, CurveEvaluate, CurveKind};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::heal::gap::{VertexEdgeGap, VertexFaceGap};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, PI};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::poly::PolyVertexId;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::proto_topology::p1::owning_topology;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology::{self as topo};
use crate::topology::vertexuse;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, LoopuseStart, RegionId, ShellId,
    VertexId, VertexuseId, VertexuseOwner,
};

/// Not upstream (#21511): after a point merge moved `v` to its surf/surf/surf point
/// (`SmPointClassification::MergeIntoObject`'s `SetPoint(m_vSSSPoint)`), moves the ends of
/// `v`'s edges that the move left outside `v`'s ball (farther than its tolerance by the
/// certified bound [`edge_end_reach`] uses, so no end falls between this test and
/// [`cover_merged_ends`]'s, which covers the ends inside) to `v`'s point, so the edges keep ending at the
/// vertex that bounds them. Upstream moves only the vertex and leaves those ends behind,
/// past `AssertValid`'s edge-end test (half the vertex tolerance), and no tolerance can
/// cover them without the ball swallowing geometry the vertex does not bound.
///
/// The geometry decides the edit, one per edge; none is tried after another fails:
/// 1. `v`'s point lies on the curve ([`point_on_curve`]: an intersection edge of exact
///    surfaces), one end is far and moving it there keeps the edge one increasing traversal
///    of the curve: [`retrimmed_interval`], the curve unchanged and the far end's parameter
///    moved to the point's. Exact, and the curve keeps its class.
/// 2. Otherwise, only for a wire edge (no face uses it): [`curve_with_moved_end`] at every far end
///    (a closed edge moves both), the curve itself edited to end at `v`'s point. A line
///    stays a line; a B-spline, ellipse, hyperbola or parabola becomes a B-spline, since a
///    conic cannot end at a point off it and stay that conic. An edge of a face is never
///    edited this way: the edit would pull the curve off the face's surface over the
///    changed span, trading the edge-end gap for an edge/face gap. Such an edge is moved
///    only by the exact re-trim, which keeps it on its unchanged curve. A wire edge is
///    edited only when case 1 does not hold (a closed one, with both ends far, always:
///    no one parameter is both of its ends).
///
/// The edge's curve is read as an exact copy ([`crate::topology::edge::evaluation_curve`]:
/// no knot fix-up), so a re-trim installs the curve the edge held, unchanged. The kept
/// edit's curve gets the edge as owner and then the edge's tolerance recorded
/// ([`Curve::set_owner_zone_tol_3d`] keys the record to the owner).
/// The kept edit sets the curve with [`crate::topology::edge::set_curve`] (`SetCurve`: the
/// change is notified, which deletes the edge uses' UV trim curves, which end at the old
/// point, as upstream deletes them when the surf/surf/surf point edits an edge curve,
/// `sm_SetXSectEdgeThroughPoint`), then the edge interval with
/// [`crate::topology::edge::set_interval`] when it changed, in
/// [`crate::topology::edge::replace_3d_curve`]'s order. (The edge's brep notification
/// carries no spatial-cache slot, so no cached box goes stale between the two.)
/// An edit is certified by [`edge_end_edit_certified`]: every far end moved and within
/// half `v`'s tolerance, and every other end of the edge that was within half its
/// vertex's tolerance still within it. It is kept only when, besides, the geometry it adds
/// to the edge is proven not to reach what the edge does not bound ([`added_span_reaches`]:
/// the far vertices of `v`'s other edges, and for a face's edge, each face's surface over
/// the face's domain), so the edit never runs the edge through such a vertex or off a face
/// (#21898). The other edges at `v` themselves are not tested.
/// When the chosen edit is not certified or cannot be made, and for a curve neither edit
/// applies to, the edge is left as upstream leaves it.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of
/// [`crate::topology::edge::set_curve`] and [`crate::topology::edge::set_interval`];
/// [`SolidError::Cancelled`] or [`SolidError::OutOfFuel`] from [`point_on_curve`]'s solve
/// (the edge it was solving for is not edited; edges
/// before it in the walk may already be). Any other failed edit of a curve leaves
/// its edge as it is.
pub fn carry_far_edge_ends(
    k: &Kernel,
    b: &mut Brep,
    v: VertexId,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
) -> Result<()> {
    use crate::topology::edge;
    let at = b.vertex(v)?.point;
    let tol = tolerance(b, v)?;
    for x in edges(b, v, None)? {
        let (s0, s1) = edge::start_end_vertices(b, x)?;
        // an exact copy: a curve nested past the copy bound is left as it is
        let Ok(Some(curve)) = edge::evaluation_curve(b, x) else {
            continue;
        };
        let rec = b.edge(x)?;
        let (interval, edge_tol) = (rec.interval, rec.tolerance);
        let ends = [s0, s1];
        let params = [interval.evaluate(0.0), interval.evaluate(1.0)];
        // the ends at `v` that `cover_merged_ends` cannot cover: certified bound outside its
        // ball (the evaluated distance for a curve with no error bound; NaN is not outside)
        let mut far = [false; 2];
        for (i, (&end, &t)) in ends.iter().zip(params.iter()).enumerate() {
            if end != Some(v) {
                continue;
            }
            let Ok(p) = curve.evaluate_point(k, t) else {
                continue;
            };
            let reach = certified_end_distance(k, &curve, t, at).unwrap_or_else(|| at.distance(p));
            if reach > tol {
                if let Some(slot) = far.get_mut(i) {
                    *slot = true;
                }
            }
        }
        if far == [false; 2] {
            continue;
        }
        let old = (&curve, &interval);
        let mut kept: Option<(Curve, Extent1d)> = None;
        let on_curve = if far[0] == far[1] {
            None
        } else {
            point_on_curve(k, &curve, at, tol)?
        };
        let retrim = on_curve
            .map(|t| seam_parameter(k, &curve, far, t, at, tol))
            .and_then(|t| retrimmed_interval(&curve, &interval, far, t));
        if let Some(iv) = retrim {
            // 1. the point on the curve within the edge's traversal: the curve kept, its far
            // end re-trimmed to it
            if edge_end_edit_certified(k, b, ends, old, (&curve, &iv), far)?
                && !added_span(&interval, &iv).map_or(Ok(false), |span| {
                    added_span_reaches(k, b, v, x, (&curve, &span))
                })?
            {
                // the exact copy of the edge's own curve, unchanged
                kept = Some((curve, iv));
            }
        } else if edge::faces(b, x, None)?.is_empty() {
            // 2. the point off a wire edge's curve: the curve edited to end at it
            let mut moved: Option<Curve> = None;
            let mut moved_ends = [false; 2];
            for (i, &is_far) in far.iter().enumerate() {
                if !is_far {
                    continue;
                }
                let at_start = i == 0;
                let current = moved.as_ref().unwrap_or(&curve);
                // a curve the edit cannot be made on is left as it is: never a refusal
                if let Ok(Some(c)) = curve_with_moved_end(k, current, &interval, at_start, at) {
                    moved = Some(c);
                    if let Some(slot) = moved_ends.get_mut(i) {
                        *slot = true;
                    }
                }
            }
            if let Some(c) = moved.filter(|_| moved_ends == far) {
                if edge_end_edit_certified(k, b, ends, old, (&c, &interval), far)?
                    && !added_span_reaches(k, b, v, x, (&c, &interval))?
                {
                    kept = Some((c, interval));
                }
            }
        }
        let Some((new_curve, new_interval)) = kept else {
            continue;
        };
        let new_curve = {
            let mut c = new_curve;
            let owner = (env.key_of)(EntityRef::Edge(x));
            let _ = c.set_owner(Some(owner), Some(crate::topology::brep::p2::brep_ref(b)));
            c.set_owner_zone_tol_3d(Some(edge_tol));
            c
        };
        let options = edge::SetCurveOptions {
            delete_old_curve: true,
            ..edge::SetCurveOptions::default()
        };
        let _ = edge::set_curve(b, x, Some(new_curve), options, env, [None, None])?;
        if new_interval != interval {
            edge::set_interval(b, x, &new_interval)?;
        }
    }
    Ok(())
}
