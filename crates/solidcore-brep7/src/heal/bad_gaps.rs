// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::bad_gaps` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::heal::bad_gaps::*;

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{ignored, native_failure, Result, SolidError};
use crate::geom::assert_array::AssertArray;
use crate::geom::certified::next_up;
use crate::geom::extent1d::Extent1d;
use crate::geom::tol::LARGE_SMALL_SIZE_RATIO;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::heal::gap::{EdgeEdgeGap, EdgeFaceGap, Gap, VertexEdgeGap, VertexFaceGap};
use crate::heal::stitch::bounds;
use crate::heal::tolerance_defects::{planar_trim, plane_map, re_ended_ends};
use crate::kernel::Kernel;
use crate::math::{Point3, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::query::curve_surface_gap::{
    curve_face_gap_bound_within, line_evaluation_slack, point_face_gap_bound,
};
use crate::surface::surface::p2::DropCurveFail;
use crate::surface::surface::Surface;
use crate::topology::brep::validation::{
    edge_tube_reaches_trimmed, vertex_ball_reaches, GROWTH_PAST_RATIO,
};
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::{
    edge, face, loopuse, trimming_tools, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId,
    LoopId, ObjectHandle, VertexId, VertexuseId,
};

/// Re-enclose a copied boundary whose old width exceeds the result's limit.
/// Build missing trims on the copy before proving the widths it will keep.
pub(crate) fn tighten_copied_edge_tolerances(
    k: &mut Kernel,
    b: &mut Brep,
    copied: &BTreeSet<EdgeId>,
) -> Result<()> {
    let limit = LARGE_SMALL_SIZE_RATIO * b.tolerance();
    for &e in copied {
        k.check_cancelled(OP)?;
        if !b
            .edges()
            .get(e)
            .is_some_and(|edge| edge.tolerance.is_finite() && edge.tolerance >= limit)
        {
            continue;
        }
        // A failed tightening leaves the boundary as the merge produced it.
        let _ = native_failure(b.with_rollback(
            |b| {
                if !prepare_copied_edge_trims(k, b, e)? {
                    return Ok(false);
                }
                Ok(tighten_wide_edges(k, b, [e])?.0 != 0)
            },
            |r| matches!(r, Ok(true)),
        ))?;
    }
    Ok(())
}

/// Remove proved excess width from tolerances; nothing grows, and all curves, trims, surfaces
/// and points stay in place.
///
/// First every candidate edge at or past the body's limit ([`tighten_wide_edges`]). Then, where
/// the body's tolerance is still wider than the context's zone tolerance and a face's coincident
/// edge tests (`SmFace` #33, #34) or a loop's side test (`SmLoop` #2) fail, every edge, vertex and
/// face goes to the width its geometry is proved to need, and the body to the smallest
/// tolerance those widths allow ([`tighten_to_proved_widths`]): an import's uniform tolerance
/// can be wider than the features it holds apart. A face that still fails then stays reported.
/// The candidate list may include edges that cleanup removed from the body.
pub fn tighten_wide_tolerances(
    k: &mut Kernel,
    b: &mut Brep,
    candidates: impl IntoIterator<Item = EdgeId>,
) -> Result<Tightened> {
    let (edges, vertices) = tighten_wide_edges(k, b, candidates)?;
    let mut tightened = Tightened {
        edges,
        vertices,
        body: false,
    };
    if let Some((edges, vertices)) = tighten_to_proved_widths(k, b)? {
        tightened.edges += edges;
        tightened.vertices += vertices;
        tightened.body = true;
    }
    Ok(tightened)
}

/// Lower a body whose tolerance is wider than its features to the widths its geometry is proved
/// to need ([`tighten_wide_tolerances`]' second step). Each edge goes to its certified width
/// ([`certified_edge_width`]) and each vertex to the widest of its edges where its own width is
/// certified ([`certified_vertex_width`]), never under the context's zone tolerance; an entity
/// whose width is not proved keeps its tolerance. A face goes to its narrowest edge's width. The
/// body then goes to the smallest tolerance that keeps every entity inside the check's ratio
/// band (over 0.99 times the body's, under [`LARGE_SMALL_SIZE_RATIO`] times it), and an entity
/// under it rises to it. Nothing ends wider than it was: where the band would need that, nothing
/// changes. The change stands only where the checks of every face and edge do not regress.
///
/// Returns the edges and vertices lowered, `None` where nothing changed.
fn tighten_to_proved_widths(k: &mut Kernel, b: &mut Brep) -> Result<Option<(usize, usize)>> {
    use crate::topology::brep::p1 as brep1;
    let zone = k.tolerances.zone_tol_3d;
    let body_old = b.tolerance();
    if !body_old.is_finite() || !zone.is_finite() || zone <= 0.0 || body_old <= zone {
        return Ok(None);
    }
    let faces = brep1::faces(b, None)?;
    let mut failing = false;
    for &f in &faces {
        k.check_cancelled(OP)?;
        if fails_spacing_tests(k, b, f)? {
            failing = true;
            break;
        }
    }
    if !failing {
        return Ok(None);
    }
    let edges = brep1::edges(b, None)?;
    let vertices = brep1::vertices(b, None)?;
    let mut edge_widths = Vec::new();
    for &e in &edges {
        k.check_cancelled(OP)?;
        let old = b.edge(e)?.tolerance;
        let proved = if old.is_finite() && old > zone {
            certified_edge_width(k, b, e, old)?
        } else {
            None
        };
        edge_widths.push((e, old, proved.map_or(old, |w| w.max(zone).min(old))));
    }
    if edge_widths.iter().all(|&(_, old, new)| new >= old) {
        return Ok(None);
    }
    let kept = b.with_rollback(
        |b| {
            use super::tolerance_defects::{is_fatal_error, local_check};
            let before = local_check(k, b, &faces, &edges)?;
            let lowered = match lower_to_widths(k, b, &edge_widths, &vertices, &faces, body_old) {
                Ok(Some(lowered)) => lowered,
                Err(err) if is_fatal_error(&err) => return Err(err),
                Ok(None) | Err(_) => return Ok(None),
            };
            let after = match local_check(k, b, &faces, &edges) {
                Ok(after) => after,
                Err(err) if is_fatal_error(&err) => return Err(err),
                Err(_) => return Ok(None),
            };
            let regressed = match (before.as_ref(), after.as_ref()) {
                (Some(before), Some(after)) => after.regressed_from(before),
                _ => false,
            };
            Ok((!regressed).then_some(lowered))
        },
        |r| matches!(r, Ok(Some(_))),
    )?;
    Ok(kept)
}

/// Remove excess width only from edge tolerances at or past the body's limit. The edge's
/// tube covers both the distance to each surface and the distance to every trim;
/// at each end, the vertex bounds the two incident curve ends' separation by
/// twice its largest gap. All curves, trims, surfaces and points stay in place.
/// The candidate list may include edges that cleanup removed from the body.
pub(super) fn tighten_wide_edges(
    k: &mut Kernel,
    b: &mut Brep,
    candidates: impl IntoIterator<Item = EdgeId>,
) -> Result<(usize, usize)> {
    use super::tolerance_defects::{try_width, WidthTarget};
    let limit = LARGE_SMALL_SIZE_RATIO * b.tolerance();
    let mut ends = BTreeMap::new();
    let mut tightened_edges = 0;
    for e in candidates {
        let Some(edge) = b.edges().get(e) else {
            continue;
        };
        let width = edge.tolerance;
        if !width.is_finite() || width < limit {
            continue;
        }
        k.check_cancelled(OP)?;
        // The edge/face gap is the costliest of the bounds by far (a bisection over the whole
        // edge on each of its faces), and the edge is tightened only when every other bound
        // proves too, to a width under `limit`: they are read first, and the gap only for an
        // edge that passes them. An edge any of them refuses is as it was without the gap
        // being read. Where one of them fails with an error the edge's own gap decides, as
        // it did before them: none, the edge is left; a gap, the error stands.
        let others = match other_needs(k, b, e, limit) {
            Ok(others) => others,
            Err(err) if err.is_unported_or_cancelled() => return Err(err),
            Err(err) => {
                if super::heal_data::p2::certified_edge_face_gap(k, b, e, limit / 100.0)?.is_none()
                {
                    continue;
                }
                return Err(err);
            }
        };
        let Some((needed, proved)) = others else {
            continue;
        };
        // (the gap enters the width through a maximum with the others: a bound at most
        // `needed` is not needed exactly)
        let Some(gap) = super::heal_data::p2::certified_edge_face_gap_capped(
            k,
            b,
            e,
            limit / 100.0,
            Some(needed),
        )?
        else {
            continue;
        };
        let needed = needed.max(gap);
        if needed < limit {
            let faces = edge::faces(b, e, None)?;
            if try_width(k, b, &faces, &[e], WidthTarget::Edge(e), needed)? {
                ends.extend(proved);
                tightened_edges += 1;
            }
        }
    }
    let mut tightened_vertices = 0;
    for (v, gap) in ends {
        k.check_cancelled(OP)?;
        let width = b.vertex(v)?.tolerance;
        if !width.is_finite() || width < limit {
            continue;
        }
        let mut needed = b.tolerance().max((Ivl::from(2.0) * Ivl::from(gap)).hi);
        for e in vertex::edges(b, v, None)? {
            needed = needed.max(b.edge(e)?.tolerance);
        }
        if needed < limit && trim_ends_within(k, b, v, needed)? {
            let edges = vertex::edges(b, v, None)?;
            let faces = super::tolerance_defects::affected_faces(b, &edges, &[v])?;
            if try_width(k, b, &faces, &edges, WidthTarget::Vertex(v), needed)? {
                tightened_vertices += 1;
            }
        }
    }
    Ok((tightened_edges, tightened_vertices))
}
