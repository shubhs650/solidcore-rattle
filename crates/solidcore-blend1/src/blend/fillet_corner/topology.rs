// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

use crate::math::det;

use crate::blend::fillet_corner::p1::test_g1_continuity;
use crate::blend::fillet_corner::p3::FilletCornerKind;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletVertex;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::error::blend::{BlendFailure, CornerInput, CornerShape, FilletSetUp};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::surface::surface::Surface;
use crate::topology::edge;
use crate::topology::edgeuse::{p1 as eu1, p2 as eu2, p3 as eu3};
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, Vertex, VertexId};
use std::collections::BTreeMap;

const OP: &str = "blend::fillet_corner::topology::make_nx1_corner_topology";
pub const OP_NX2: &str = "blend::fillet_corner::topology::make_nx2_corner_topology";
pub const OP_NXN: &str = "blend::fillet_corner::topology::make_convex_nxn_corner_topology";

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

pub fn need<T>(value: Option<T>, reason: &'static str) -> Result<T> {
    value.ok_or_else(|| invalid(reason))
}

/// Why a fillet edge without its primary edge use is the kernel's fault.
pub const NO_PRIMARY_EU: &str = "the fillet edge just made has no primary edge use, though making a \
     fillet edge makes its primary edge use and that use's mate";

/// Why a blended edge use of the corner without a solver is the kernel's fault.
pub const NO_SOLVER_OF_BLENDED_EU: &str = "a blended edge use of the corner has no solver, though \
     the executive makes a solver for every edge it blends before it makes the corners";

/// Why a solver without an offset surface for a rail is the kernel's fault.
pub const NO_SOLVER_SURFACE: &str = "a blend's solver has no offset surface for a rail, though the \
     solver's setup makes both rails' offset surfaces before the corners are made";

/// A reviewed defect of the corner topology at `op` ([`BlendFailure::Defect`], guide rule
/// 4): `why` names the step and why it is the kernel's fault. Status `SM_ERR`, as the
/// `SE(SM_ERR)` it replaces.
#[track_caller]
pub fn defect(op: &'static str, why: &'static str) -> SolidError {
    SolidError::blend(op, BlendFailure::Defect { why })
}

/// [`defect`] with the status `SM_ERR_NULL_POINTER` of the `NER` it replaces: something the
/// kernel built, or found, before the corner is not there (guide rule 2).
#[track_caller]
pub fn missing_defect(op: &'static str, why: &'static str) -> SolidError {
    Failure::new(op, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// The corner's edges meet at its vertex in `shape`, which the corner topology does not
/// build ([`BlendFailure::CornerShapeNotBuilt`], guide rule 8), with the status of the site
/// it replaces.
#[track_caller]
pub fn shape_not_built(op: &'static str, shape: CornerShape) -> SolidError {
    SolidError::blend(op, BlendFailure::CornerShapeNotBuilt(shape))
}

/// A corner step at `op` is given a corner, or a pseudo-B-rep, that lacks `input` or holds
/// it otherwise than the corner topology makes it, about `entity` where the step has one
/// ([`BlendFailure::CornerInputInvalid`]): invalid input, as the steps are public and read a
/// `FilletCorner` and a `FilletBrep` a caller can build. Status `status`, that of the site
/// it replaces.
#[track_caller]
pub fn corner_input(
    op: &'static str,
    input: CornerInput,
    entity: Option<EntityRef>,
    status: i32,
) -> SolidError {
    // (the failure takes its entity from the cause)
    Failure::new(op, BlendFailure::CornerInputInvalid { input, entity })
        .with_status(status)
        .into_error()
}

/// A link of the fillet structures a corner step at `op` reads is not there
/// ([`BlendFailure::FilletSetUpInvalid`]), about `entity` where the step has one: invalid
/// input, as for [`corner_input`]. Status `status`, that of the site it replaces.
#[track_caller]
pub fn set_up(
    op: &'static str,
    part: FilletSetUp,
    entity: Option<EntityRef>,
    status: i32,
) -> SolidError {
    let failure = Failure::new(op, BlendFailure::FilletSetUpInvalid(part));
    match entity {
        Some(at) => failure.at(at),
        None => failure,
    }
    .with_status(status)
    .into_error()
}

/// A fillet edge `e` without its original face ([`FilletSetUp::OriginalFace`] at the
/// edge, `SM_ERR_NULL_POINTER`: upstream `NER`).
#[track_caller]
pub fn no_original_face(op: &'static str, e: EdgeId) -> SolidError {
    set_up(
        op,
        FilletSetUp::OriginalFace,
        Some(EntityRef::Edge(e)),
        SM_ERR_NULL_POINTER,
    )
}

pub fn edge_of(target: &Brep, eu: EdgeuseId) -> Result<EdgeId> {
    need(eu1::edge(target, eu)?, "edge use without edge")
}

pub fn radial(target: &Brep, eu: EdgeuseId) -> Result<EdgeuseId> {
    need(eu1::radial(target, eu)?, "edge use without radial")
}

pub fn vertex_of(target: &Brep, eu: EdgeuseId) -> Result<Option<VertexId>> {
    let vu = need(eu1::vertexuse(target, eu)?, "edge use without vertex use")?;
    Ok(target.vertexuse(vu)?.vertex)
}

pub fn find_side_edgeuse(
    target: &Brep,
    filleted: EdgeuseId,
    side: EdgeuseId,
) -> Result<Option<EdgeuseId>> {
    let filleted_edge = eu1::edge(target, filleted)?;
    let cw = need(
        eu1::cw_edgeuse(target, side)?,
        "side edge use without CW neighbour",
    )?;
    if filleted_edge == eu1::edge(target, cw)? {
        return Ok(Some(side));
    }
    let side = radial(target, side)?;
    let ccw = need(
        eu1::ccw_edgeuse(target, side)?,
        "side radial without CCW neighbour",
    )?;
    Ok((filleted_edge == eu1::edge(target, ccw)?).then_some(side))
}

/// The unit tangent of `edge` at `vertex`, pointing away from it.
pub fn leaving_tangent(k: &Kernel, target: &Brep, e: EdgeId, vertex: VertexId) -> Result<Option<Vec3>> {
    let Some(curve) = edge::curve(target, e)? else {
        return Ok(None);
    };
    let ivl = edge::interval(target, e)?;
    let at_start = edge::start_vertex(target, e)? == Some(vertex);
    let t = if at_start { ivl.min() } else { ivl.max() };
    let pv = curve.evaluate(k, t, 1, true, true)?;
    let Some(&d) = pv.get(1) else {
        return Ok(None);
    };
    let d = if at_start { d } else { d * -1.0 };
    let len = d.length();
    if len.is_nan() || len <= EFF_ZERO {
        return Ok(None);
    }
    Ok(Some(d * (1.0 / len)))
}

pub fn same_convexity_edges(
    k: &Kernel,
    target: &mut Brep,
    first: EdgeuseId,
    second: EdgeuseId,
    vertex: VertexId,
) -> Result<bool> {
    let concave = if eu2::is_convex_radial_sector(k, target, first, 5, false, 0.0)? {
        if edge::is_manifold(target, edge_of(target, first)?)? {
            let mate = need(eu1::mate(target, first)?, "filleted edge use without mate")?;
            Some(radial(target, mate)?)
        } else {
            None
        }
    } else {
        Some(first)
    };
    // Native SER(SM_ERR) returns a nonzero status through this SmBoolean.
    let Some(concave) = concave else {
        return Ok(true);
    };
    let second_edge = eu1::edge(target, second)?;
    let mut side = need(
        eu1::corner_mate_edgeuse(target, concave, Some(vertex))?,
        "concave edge use without corner mate",
    )?;
    if eu1::edge(target, side)? != second_edge {
        side = need(
            eu1::corner_mate_edgeuse(target, radial(target, concave)?, Some(vertex))?,
            "concave radial without corner mate",
        )?;
    }
    Ok(!eu2::is_convex_radial_sector(
        k, target, side, 5, false, 0.0,
    )?)
}

/// A failed callee makes the fork's `FALSE`-returning helpers answer `FALSE`; an
/// `Unported` one still propagates.
pub fn or_false(r: Result<bool>) -> Result<bool> {
    match r {
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(false),
        Ok(v) => Ok(v),
    }
}

/// `sm_CheckTangentialEdgeuseAtVertex` (the fork's tangency-labs/smlib@d5ebcb3): whether
/// the two faces of `eu`'s edge meet tangentially (the same way round) at `vertex`.
pub fn check_tangential_edgeuse_at_vertex(
    k: &Kernel,
    target: &mut Brep,
    eu: EdgeuseId,
    vertex: VertexId,
    ang_tol_deg: f64,
) -> Result<bool> {
    or_false((|| {
        let e = edge_of(target, eu)?;
        if edge::is_closed(target, e)? || !edge::is_manifold(target, e)? {
            return Ok(false);
        }
        let Some(curve) = edge::curve(target, e)? else {
            return Ok(false);
        };
        let ivl = edge::interval(target, e)?;
        let (lo, hi) = (
            curve.evaluate_point(k, ivl.min())?,
            curve.evaluate_point(k, ivl.max())?,
        );
        let at = target.vertex(vertex)?.point;
        let t = if lo.distance_squared(at) <= hi.distance_squared(at) {
            ivl.min()
        } else {
            ivl.max()
        };
        check_tangential_edgeuse_at_parameter(k, target, eu, t, ang_tol_deg)
    })())
}

/// Whether the faces of the side edge meet tangentially at the actual rail crossing.
pub fn check_tangential_edgeuse_at_parameter(
    k: &Kernel,
    target: &mut Brep,
    eu: EdgeuseId,
    t: f64,
    ang_tol_deg: f64,
) -> Result<bool> {
    or_false((|| {
        let opts = eu3::BinormalOptions::default();
        let n1 = eu3::evaluate_binormal(k, target, eu, t, false, &opts)?.face_normal;
        let rad = radial(target, eu)?;
        let n2 = eu3::evaluate_binormal(k, target, rad, t, false, &opts)?.face_normal;
        Ok(n1.dot(n2) > 0.0 && n1.is_parallel_to(n2, ang_tol_deg))
    })())
}

/// WR-600 (the fork's tangency-labs/smlib@7992ec7, which the blend corner's End carries,
/// #2500): a side edge of an End's corner whose faces meet tangentially at `vertex` (a
/// bar's flat side running onto the cylinder its round end lies on) has no convexity, so
/// it is never of the opposite one: its entry of `same` (`same_convexity_edges` of each
/// side) becomes `true`. Such an edge that is also a tangent seam the rail on its side
/// crosses ([`is_tangent_seam_at_vertex`], the fork's tangency-labs/smlib@856b54e) is a
/// tangent side (`bTangentSide`, the second array): the rail's tangent end (a rail/edge
/// crossing, the end rib solved from the tangent end, the cap edge the seam's own curve).
pub fn tangent_sides_same_convexity(
    k: &Kernel,
    target: &mut Brep,
    filleted: EdgeuseId,
    sides: [EdgeuseId; 2],
    vertex: VertexId,
    tan_tol_deg: f64,
    mut same: [bool; 2],
) -> Result<([bool; 2], [bool; 2])> {
    let mut tangent_side = [false, false];
    for ((side, same), tangent) in sides
        .into_iter()
        .zip(same.iter_mut())
        .zip(tangent_side.iter_mut())
    {
        if check_tangential_edgeuse_at_vertex(k, target, side, vertex, tan_tol_deg)? {
            *same = true;
            *tangent = is_tangent_seam_at_vertex(k, target, filleted, side, vertex, tan_tol_deg)?;
        }
    }
    Ok((same, tangent_side))
}

/// `sm_IsTangentSeamAtVertex` (the fork's tangency-labs/smlib@856b54e, WR-600): whether the side edge of `eu` is a
/// tangent seam T at `vertex` that the rail on its side crosses, a tangent end. Its
/// faces meet tangentially at the vertex and their normal curvatures across it differ
/// (by more than `SM_EFF_ZERO_SQRT (1 + |k0| + |k1|)`), so the face across it is a
/// different surface touching the rail's face along T (a bar's flat side running into
/// the cylinder of its round end), not one surface split by a tangent edge; nor is it
/// the filleted edge's G1 continuation across the vertex, which the rail runs alongside.
/// Any failed evaluation answers `false`, as the fork's.
pub fn is_tangent_seam_at_vertex(
    k: &Kernel,
    target: &mut Brep,
    filleted: EdgeuseId,
    eu: EdgeuseId,
    vertex: VertexId,
    ang_tol_deg: f64,
) -> Result<bool> {
    if !check_tangential_edgeuse_at_vertex(k, target, eu, vertex, ang_tol_deg)? {
        return Ok(false);
    }
    or_false((|| {
        let filleted_edge = eu1::edge(target, filleted)?;
        let e = edge_of(target, eu)?;
        if test_g1_continuity(k, target, Some(vertex), filleted_edge, Some(e), ang_tol_deg)?.0 {
            return Ok(false);
        }
        let Some(curve) = edge::curve(target, e)? else {
            return Ok(false);
        };
        let ivl = edge::interval(target, e)?;
        let (lo, hi) = (
            curve.evaluate_point(k, ivl.min())?,
            curve.evaluate_point(k, ivl.max())?,
        );
        let at = target.vertex(vertex)?.point;
        let t = if lo.distance_squared(at) <= hi.distance_squared(at) {
            ivl.min()
        } else {
            ivl.max()
        };

        // each face's normal curvature across T, its binormal there, signed by the
        // faceuse normal
        let mut kappa = [0.0_f64; 2];
        let uses = [eu, radial(target, eu)?];
        let opts = eu3::BinormalOptions {
            want_uv_vector: true,
        };
        for (kappa, use_) in kappa.iter_mut().zip(uses) {
            let eval = eu3::evaluate_binormal_uv(k, target, use_, t, false, &opts)?;
            let Some(face) = eu1::face(target, use_)? else {
                return Ok(false);
            };
            let Some(surface) = target.face(face)?.surface.as_ref() else {
                return Ok(false);
            };
            let Some(uv_dir) = eval.uv_vector else {
                return Ok(false);
            };
            let derivs =
                surface.evaluate_directional_derivs(k, eval.eval.uv, uv_dir, 2, true, true)?;
            let (Some(d1), Some(d2)) = (derivs.get(1), derivs.get(2)) else {
                return Ok(false);
            };
            let speed_sq = d1.dot(*d1);
            if speed_sq < EFF_ZERO {
                return Ok(false);
            }
            *kappa = eval.eval.face_normal.dot(*d2) / speed_sq;
        }
        let [k0, k1] = kappa;
        Ok((k0 - k1).abs() > EFF_ZERO_SQRT * (1.0 + k0.abs() + k1.abs()))
    })())
}

/// `same_convexity_edges_round_vertex` (the fork's tangency-labs/smlib@d5ebcb3): whether
/// `edge2`, anywhere round the vertex, has the convexity of `first`'s edge.
pub fn same_convexity_edges_round_vertex(
    k: &Kernel,
    target: &mut Brep,
    first: EdgeuseId,
    edge2: EdgeId,
) -> Result<bool> {
    let concave = if eu2::is_convex_radial_sector(k, target, first, 5, false, 0.0)? {
        if edge::is_manifold(target, edge_of(target, first)?)? {
            let mate = need(eu1::mate(target, first)?, "filleted edge use without mate")?;
            Some(radial(target, mate)?)
        } else {
            None
        }
    } else {
        Some(first)
    };
    // Native SE(SM_ERR) returns FALSE.
    let Some(concave) = concave else {
        return Ok(false);
    };
    let Some(region) = eu1::shell(target, concave)?
        .map(|s| eu1::shell_region(target, s))
        .transpose()?
    else {
        return Ok(false);
    };
    for eu in edge::edgeuses(target, edge2, None, None)? {
        if let Some(shell) = eu1::shell(target, eu)? {
            if eu1::shell_region(target, shell)? == region {
                return Ok(!eu2::is_convex_radial_sector(k, target, eu, 5, false, 0.0)?);
            }
        }
    }
    Ok(false)
}

pub fn is_fillet_side_face(target: &Brep, filleted: EdgeuseId, face: Option<FaceId>) -> Result<bool> {
    if face == eu1::face(target, filleted)? {
        return Ok(true);
    }
    Ok(face == eu1::face(target, radial(target, filleted)?)?)
}
