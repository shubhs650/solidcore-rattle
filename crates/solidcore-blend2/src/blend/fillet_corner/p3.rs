// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_corner::p3::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use crate::blend::blend_corner::{BlendCornerEvent, BlendEnd};
use crate::blend::fillet_corner::p1;
use crate::blend::fillet_corner::p2::find_concave_edgeuses;
use crate::blend::fillet_corner::topology::{
    check_tangential_edgeuse_at_parameter, corner_input, is_tangent_seam_at_vertex,
    no_original_face, set_up, shape_not_built,
};
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_geom::p1::{
    FilStatus, FilletBrep, FilletCornerId, FilletCornerType, FilletEdgeType, FilletErrorType,
    FilletGeomId, FilletSolverId, FilletVertex, FilletVertexType,
};
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::blend::fillet_solver::p5::edge_bounds_material_linked;
pub(crate) use crate::blend::ids::FilletCornerKind;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, CornerInput, CornerPatchMiss, CornerShape, FilletSetUp};
use crate::error::{ignored, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{rad_to_deg, Point3, Vec3, BIG_DOUBLE};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::{p1 as eu1, p2 as eu2};
use crate::topology::{
    edge, vertex as vertex_of, Brep, EdgeId, EdgeuseId, FaceId, VertexId, VertexuseId,
};

/// `SmVertex::SetPoint` on a pseudo-B-rep vertex: the notification resets the cached
/// gaps of every vertex use, then the point is stored.
pub fn set_vertex_point(pseudo: &mut FilletBrep, v: VertexId, point: Point3) -> Result<()> {
    let brep = pseudo.brep_mut();
    for vu in brep.vertex(v)?.vertexuses.clone() {
        let rec = brep.vertexuse_mut(vu)?;
        rec.vertex_edge_gap.reset();
        rec.vertex_face_gap.reset();
    }
    brep.vertex_mut(v)?.point = point;
    Ok(())
}

/// `pFrom->Remove(pVU); pTo->PostInsert(pVU)` for a vertex use of the pseudo B-rep.
pub fn move_vertexuse(
    pseudo: &mut FilletBrep,
    vu: VertexuseId,
    from: VertexId,
    to: VertexId,
) -> Result<()> {
    let brep = pseudo.brep_mut();
    brep.vertex_mut(from)?.vertexuses.retain(|&x| x != vu);
    brep.vertexuse_mut(vu)?.vertex = Some(to);
    brep.vertex_mut(to)?.vertexuses.push(vu);
    Ok(())
}

/// The primary edge use of a pseudo-B-rep edge (`GetPrimaryEdgeuse`), required: a fillet
/// edge without one is invalid input ([`FilletSetUp::PrimaryEdgeUse`] at the edge,
/// `SM_ERR_NULL_POINTER`), as a caller can give the corner steps such an edge
/// (`FilletBrep::new`, a pub `FilletCorner::edges`).
pub fn primary_eu(pseudo: &FilletBrep, e: EdgeId, op: &'static str) -> Result<EdgeuseId> {
    eu1::primary_edgeuse(pseudo.brep(), e)?.ok_or_else(|| {
        set_up(
            op,
            FilletSetUp::PrimaryEdgeUse,
            Some(EntityRef::Edge(e)),
            SM_ERR_NULL_POINTER,
        )
    })
}

/// Not upstream (#16404): whether a face around the vertex closes to a cusp between a blended
/// edge and an edge of the other convexity not blended there: in some face's loop the two edges
/// leave the vertex along one tangent, within `tangency_tol_radians` and in the same sense, so
/// the face's corner angle between them is zero (a boss's concave base circle tangent to the
/// convex rim of the face it stands on). The blend's contact line on that face is squeezed
/// between the two edges, and past the other edge it would have to roll on the far side of the
/// faces, which a blend cannot cross to (as a tangent chain does not run on into an edge of the
/// other convexity): no blend of any size fits. Where both are convex or both concave the blend
/// may run over the other edge, so that is not this case; nor are two edges that run on into
/// each other (opposite senses), two uses of one edge, a pair neither blended, an edge not
/// blended whose faces are tangent (no convexity), and a tangent that cannot be evaluated or is
/// shorter than `SM_EFF_ZERO`.
///
/// A pair both blended and of one convexity closes the face to a cusp too: the two blends'
/// contact lines on that face are each set back from their own edge, and between two edges
/// leaving the vertex along one tangent the face has no width for either near it (a tangent
/// chain from a hole's rim on to the bottom edge the hole wall touches, #1390). A pair both
/// blended and of the two convexities is the mixed-convexity corner, with its own refusal.
///
/// Convexity is the blend's own ([`crate::blend::fillet_solver::p5::is_concave_edge`]). The walk
/// is [`FilletCorner::create_noting_roll_overs`]': each step is one face's corner at the vertex,
/// the edge use leaving it and its clockwise neighbour arriving at it. `solver_eus`: the
/// blended edge uses at the vertex, the first leaving it.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a walk that does not close or an edge use without a
/// neighbour, radial partner or edge; [`SolidError::Cancelled`] from endpoint evaluation;
/// those of the tangency and convexity tests.
pub fn face_closes_to_a_point(
    k: &Kernel,
    b: &mut Brep,
    solver_eus: &[EdgeuseId],
    tangency_tol_radians: f64,
) -> Result<bool> {
    let Some(&start_eu) = solver_eus.first() else {
        return Ok(false);
    };
    let tan_tol_deg = rad_to_deg(tangency_tol_radians);
    let is_concave_edge = crate::blend::fillet_solver::p5::is_concave_edge;
    let edge_of = |b: &Brep, eu: EdgeuseId| -> Result<EdgeId> {
        eu1::edge(b, eu)?.ok_or_else(|| invalid(OP_CREATE, "edge use without edge"))
    };
    let blended = solver_eus
        .iter()
        .map(|&eu| edge_of(b, eu))
        .collect::<Result<Vec<_>>>()?;
    // the edge use's tangent at its start (`at` 0) or end (`at` 1), along its own sense
    let tangent = |b: &Brep, eu: EdgeuseId, at: f64| -> Result<Option<Vec3>> {
        face_closing_tangent(crate::topology::edgeuse::p3::normalized_evaluate_read_only(
            k, b, eu, at, false, true,
        ))
    };
    let mut eu = start_eu;
    let mut steps = 0usize;
    let max_steps = b.edgeuses().len();
    loop {
        steps += 1;
        if steps > max_steps.saturating_add(1) {
            return Err(invalid(OP_CREATE, "walk around the vertex does not close"));
        }
        let leaving = eu;
        let arriving = eu1::cw_edgeuse(b, leaving)?
            .ok_or_else(|| invalid(OP_CREATE, "edge use without clockwise neighbour"))?;
        let (e0, e1) = (edge_of(b, leaving)?, edge_of(b, arriving)?);
        let (blended0, blended1) = (blended.contains(&e0), blended.contains(&e1));
        let both = blended0 && blended1;
        if e0 != e1 && (blended0 || blended1) {
            // both pointing away from the vertex
            let cusp = match (tangent(b, leaving, 0.0)?, tangent(b, arriving, 1.0)?) {
                (Some(d0), Some(d1)) => {
                    ignored(d0.angle_between(-d1))?.is_some_and(|a| a < tangency_tol_radians)
                }
                _ => false,
            };
            let closes = if !cusp {
                false
            } else if both {
                // two blended edges of one convexity; of two, the mixed corner
                is_concave_edge(k, b, e0)? == is_concave_edge(k, b, e1)?
            } else {
                // the edge not blended there: a smooth one (its faces tangent) has no convexity
                let other = if blended0 { arriving } else { leaving };
                !eu2::is_tangent_sector(k, b, other, tan_tol_deg, false, false)?
                    && is_concave_edge(k, b, e0)? != is_concave_edge(k, b, e1)?
            };
            if closes {
                return Ok(true);
            }
        }
        eu = eu1::radial(b, arriving)?
            .ok_or_else(|| invalid(OP_CREATE, "edge use without radial partner"))?;
        if eu == start_eu {
            return Ok(false);
        }
    }
}

/// Not upstream (T-5710): where [`face_closes_to_a_point`] finds a face closing to a cusp at
/// `vertex` between two edges leaving it along one tangent, whether the faces across those
/// two edges (the walls on either side of the closing face) themselves meet along another edge
/// through the vertex: two walls touching along a line (a rib's end face tangent to a boss's
/// cylinder along a ruling), which pinch the face between them to nothing there. With them, the
/// widest the closing face is beside the blend: from the far end of the shorter of the two
/// edges (the nearer of their far ends to the other edge) to the other edge.
/// meet along an edge through the vertex (a face that narrows to a point between two edges
/// whose walls part).
///
/// # Errors
///
/// As [`face_closes_to_a_point`]; those of the closest-point solves.
pub fn walls_touch_beside_closing_face(
    k: &Kernel,
    b: &mut Brep,
    vertex: VertexId,
    solver_eus: &[EdgeuseId],
    tangency_tol_radians: f64,
) -> Result<Option<f64>> {
    let Some(&start_eu) = solver_eus.first() else {
        return Ok(None);
    };
    let tan_tol_deg = rad_to_deg(tangency_tol_radians);
    let is_concave_edge = crate::blend::fillet_solver::p5::is_concave_edge;
    let edge_of = |b: &Brep, eu: EdgeuseId| -> Result<EdgeId> {
        eu1::edge(b, eu)?.ok_or_else(|| invalid(OP_CREATE, "edge use without edge"))
    };
    let face_of = |b: &Brep, eu: EdgeuseId| -> Result<Option<FaceId>> { eu1::face(b, eu) };
    let blended = solver_eus
        .iter()
        .map(|&eu| edge_of(b, eu))
        .collect::<Result<Vec<_>>>()?;
    let tangent = |b: &Brep, eu: EdgeuseId, at: f64| -> Result<Option<Vec3>> {
        face_closing_tangent(crate::topology::edgeuse::p3::normalized_evaluate_read_only(
            k, b, eu, at, false, true,
        ))
    };
    let mut eu = start_eu;
    let mut steps = 0usize;
    let max_steps = b.edgeuses().len();
    loop {
        steps += 1;
        if steps > max_steps.saturating_add(1) {
            return Err(invalid(OP_CREATE, "walk around the vertex does not close"));
        }
        let leaving = eu;
        let arriving = eu1::cw_edgeuse(b, leaving)?
            .ok_or_else(|| invalid(OP_CREATE, "edge use without clockwise neighbour"))?;
        let (e0, e1) = (edge_of(b, leaving)?, edge_of(b, arriving)?);
        let (blended0, blended1) = (blended.contains(&e0), blended.contains(&e1));
        if e0 != e1 && (blended0 || blended1) {
            let cusp = match (tangent(b, leaving, 0.0)?, tangent(b, arriving, 1.0)?) {
                (Some(d0), Some(d1)) => {
                    ignored(d0.angle_between(-d1))?.is_some_and(|a| a < tangency_tol_radians)
                }
                _ => false,
            };
            let closes = if !cusp {
                false
            } else if blended0 && blended1 {
                is_concave_edge(k, b, e0)? == is_concave_edge(k, b, e1)?
            } else {
                let other = if blended0 { arriving } else { leaving };
                !eu2::is_tangent_sector(k, b, other, tan_tol_deg, false, false)?
                    && is_concave_edge(k, b, e0)? != is_concave_edge(k, b, e1)?
            };
            if closes {
                // the walls: the faces across the two edges from the closing face
                let across = |b: &Brep, eu: EdgeuseId| -> Result<Option<FaceId>> {
                    match eu1::radial(b, eu)? {
                        Some(r) => face_of(b, r),
                        None => Ok(None),
                    }
                };
                let (Some(wall0), Some(wall1)) = (across(b, leaving)?, across(b, arriving)?) else {
                    return Ok(None);
                };
                if wall0 == wall1 {
                    return Ok(None);
                }
                // the walls touch along another edge through the vertex: one they share, or an
                // edge of one whose middle lies on the other (a boolean may leave the touch as two
                // coincident edges, the boss's seam and the line splitting the rib's end), and
                // they are tangent there (their normals parallel at its middle). Walls that cross
                // along a sharp edge are not touching: they keep the plain refusal.
                let mut touch = false;
                for x in vertex_of::edges(b, vertex, None)? {
                    if x == e0 || x == e1 {
                        continue;
                    }
                    let on = edge::faces(b, x, None)?;
                    let (on0, on1) = (on.contains(&wall0), on.contains(&wall1));
                    let meets = (on0 && on1)
                        || ((on0 || on1)
                            && edge_middle_on_face(k, b, x, if on0 { wall1 } else { wall0 })?);
                    if meets
                        && walls_tangent_at_middle(k, b, x, [wall0, wall1], tangency_tol_radians)?
                    {
                        touch = true;
                        break;
                    }
                }
                if !touch {
                    return Ok(None);
                }
                // the closing face's width beside the blend: at the far end of the shorter of the
                // two edges, the nearer of their far ends to the other edge (the far end of the
                // longer one lies beyond the face's width there)
                let mut widest = f64::INFINITY;
                for (near, far_from) in [(e0, e1), (e1, e0)] {
                    let Some(end) = edge::other_vertex(b, near, Some(vertex))? else {
                        continue;
                    };
                    // a closed edge (a circle whose seam is the vertex) ends where it starts: its far
                    // end is no width
                    if end == vertex {
                        continue;
                    }
                    let p = vertex_of::point(b, end)?;
                    if let Some(c) = crate::query::edge::closest_point(k, b, far_from, p)? {
                        if c.distance.is_finite() {
                            widest = widest.min(c.distance);
                        }
                    }
                }
                return Ok((widest > 0.0 && widest.is_finite()).then_some(widest));
            }
        }
        eu = eu1::radial(b, arriving)?
            .ok_or_else(|| invalid(OP_CREATE, "edge use without radial partner"))?;
        if eu == start_eu {
            return Ok(None);
        }
    }
}

/// Not upstream (#31207): whether two blended edges at `vertex` both shrink to it (#16654's Turn),
/// though their faces are split there by edges not blended: each blend's faces are tangent at
/// the vertex (`SmFilletNx1Corner::CheckNx1Degeneracy` of each), and every other edge of the
/// ring is smooth (its two faces tangent along it, within `tol_deg`: a periodic face's seam, one
/// surface cut in pieces). On each side the blends' rails then run on one smooth surface to the
/// vertex itself, where they meet. A binormal that cannot be evaluated is not such a vertex.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a ring edge use without an edge, and those of the
/// degeneracy and tangency tests' guards.
pub fn pinched_across_smooth_edges(
    k: &Kernel,
    b: &mut Brep,
    vertex: VertexId,
    blended: [EdgeuseId; 2],
    all_eus: &[EdgeuseId],
    tol_deg: f64,
) -> Result<bool> {
    let edge_of = |b: &Brep, eu: EdgeuseId| -> Result<EdgeId> {
        eu1::edge(b, eu)?.ok_or_else(|| invalid(OP_CREATE, "edge use without edge"))
    };
    let blended_edges = [edge_of(b, blended[0])?, edge_of(b, blended[1])?];
    for &eu in all_eus {
        let e = edge_of(b, eu)?;
        if !blended_edges.contains(&e) && !edge::is_tangent_edge(k, b, e, tol_deg, false)? {
            return Ok(false);
        }
    }
    let normal_tol_deg = tol_deg.min(crate::geom::tol::ANG_TOL_DEG);
    for eu in blended {
        if !p1::check_nx1_degeneracy_status_tol(k, b, vertex, eu, normal_tol_deg)?.unwrap_or(false)
        {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `SmFilletNx1Corner::CheckNx1Degeneracy` as `Create` tests it
/// (`if (CheckNx1Degeneracy(...))`): the routine returns an `SmBoolean`, and on an
/// evaluation failure its `SER` returns the status through it, which is nonzero, so any
/// failure selects the degenerate corner, whichever Rust error variant carries the
/// native status (an `Upstream` code, or the `InvalidInput` an evaluator reports for a
/// degenerate input, as `SmOffsetCurve::Evaluate`'s zero binormal). Only an unported
/// callee stays an error (the case is deferred).
pub fn check_nx1_degeneracy(k: &Kernel, b: &mut Brep, vertex: VertexId, eu: EdgeuseId) -> Result<bool> {
    // the status a failed side binormal evaluation returns through the SmBoolean is
    // nonzero (true); the guards (a null dereference, a dangling id, an unported callee)
    // stay errors. The fork (tangency-labs/smlib 66b02de) keeps this.
    let status = p1::check_nx1_degeneracy_status(k, b, vertex, eu)?;
    Ok(status.unwrap_or(true))
}
