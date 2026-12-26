// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::seam_turn` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::topology::brep::seam_turn::*;

use crate::curve::curve::CurveKind;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::{det, Point3, PI};
use crate::query::face::p1::surface_comparison_extent;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::{p2, p3, p4, p5};
use crate::topology::edge::NotifyEnv;
use crate::topology::face::{p1 as face1, p3 as face3, p4 as face4};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, VertexId};

/// Gives face `f` the surface `turned`, which is `f`'s own surface placed again about its axis
/// (the same point set, its seam on another ruling), in one edit ([`p3::edit_brep`], so the
/// body's attributes follow the splits and joins):
///
/// 1. the face's seam edges (both sides on `f`, [`edge::is_seam`]) are deleted, the face keeping
///    its surface ([`p4::delete_edge`]);
/// 2. the surface is replaced and the face's UV trim curves dropped ([`p2::replace_surface`]);
/// 3. the seam of `turned` is completed ([`face1::complete_merged_face_seam`]: the edges it
///    crosses are split at new vertices), and a seam edge made as a curve on the surface is
///    given that iso curve exactly as a B-spline ([`face1::store_imported_seam_curve`]);
/// 4. each vertex the old seam ended at that now only joins two edges between the same faces,
///    G1 there (within the kernel's angular tolerance), is taken out and the two edges joined
///    ([`p5::delete_topological_vertex_joining`]): they are pieces of the two faces' one
///    intersection curve, which only the seam split. `IsTopologicalVertex` is not asked: it
///    wants the two curves' parameters equal at the vertex, and two arcs a seam split are two
///    curve objects with their own parameters;
/// 5. the face's UV trim curves are made again on the turned parameterisation
///    ([`face3::create_uv_trim_curves_notified`]).
///
/// The face keeps its id and its attributes. The caller answers for `turned` being `f`'s
/// surface turned, or, for a sphere, the same sphere placed about another axis through its
/// centre and facing the same way (the local operation's `clear_sphere_poles`, which moves
/// the poles off a moved plane's rim): the same point set either way. A face with no seam
/// edge is given the surface and its seam all the same.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a face without a surface; those of the steps. On an error
/// the body is left as the failing step left it: the caller works on a copy.
pub fn turn_seam(k: &mut Kernel, b: &mut Brep, f: FaceId, turned: Surface) -> Result<()> {
    if b.face(f)?.surface.is_none() {
        return Err(SolidError::invalid_input(OP, "a face without a surface"));
    }
    let mut seams: Vec<EdgeId> = Vec::new();
    for e in face4::edges(b, f, None, false, None)? {
        if seams.contains(&e) {
            continue;
        }
        if edge::faces(b, e, None)?.as_slice() == [f] && edge::is_seam(k, b, e)? {
            seams.push(e);
        }
    }
    let mut ends: Vec<VertexId> = Vec::new();
    for &e in &seams {
        let (a, z) = edge::start_end_vertices(b, e)?;
        for v in [a, z].into_iter().flatten() {
            if !ends.contains(&v) {
                ends.push(v);
            }
        }
    }
    p3::edit_brep(k, b, |k, b, scope| {
        for &e in &seams {
            let mut env = p4::DeleteEnv::from_notify(scope.env);
            p4::delete_edge(k, b, &mut env, e, Some(f))?;
        }
        let face_ref = (scope.env.key_of)(EntityRef::Face(f));
        p2::replace_surface(
            k,
            b,
            scope.env,
            f,
            turned,
            face_ref,
            p2::OldSurface::Delete,
            false,
        )?;
        face1::complete_merged_face_seam(k, b, Some(&mut *scope.env), f)?;
        // the seam put in is the surface's iso curve on it, a curve on the surface: stored as
        // that iso curve exactly, a B-spline the record carries (a B-spline surface's or an
        // extrusion's seam; an analytic surface's seam is a line or a conic already)
        for e in face4::edges(b, f, None, false, None)? {
            let on_surface = matches!(
                b.edge(e)?
                    .curve
                    .as_ref()
                    .map(crate::curve::curve::Curve::kind),
                Some(CurveKind::CrvOnSurf(_))
            );
            if on_surface && edge::faces(b, e, None)?.as_slice() == [f] && edge::is_seam(k, b, e)? {
                face1::store_imported_seam_curve(k, b, e, scope.env)?;
            }
        }
        join_at(k, b, scope.env, &ends)?;
        face1::remove_uv_trim_curves_with_notifications(b, f, scope.env)?;
        face3::create_uv_trim_curves_notified(k, b, f, true, None, Some(&mut *scope.env))?;
        Ok(())
    })
}

/// Faces `faces` of `b`, two faces on one closed surface that its seam splits apart across
/// edge `e` (its vertices `ends`), joined into one face in place: both given the surface
/// `turned`, theirs turned about its axis so that its seam crosses neither ([`turn_seam`]),
/// `e` taken out and the faces merged ([`p5::remove_topological_joins`], which takes out only
/// a join that needs no tolerance to grow), and `ends` taken out where they split one curve of
/// the joined face's boundary ([`join_split_ends`]). The joined face, one of `faces`.
///
/// # Errors
/// [`SolidError::Unsupported`] where the faces do not join across `e`; those of the turns,
/// the merge and the joins. On an error the body is left as the failing step left it: the
/// caller works on a copy.
pub fn join_across_seam(
    k: &mut Kernel,
    b: &mut Brep,
    e: EdgeId,
    faces: [FaceId; 2],
    ends: [VertexId; 2],
    turned: &Surface,
) -> Result<FaceId> {
    for f in faces {
        turn_seam(k, b, f, turned.clone())?;
    }
    p5::remove_topological_joins(k, b, &[e], &ends)?;
    let survivor = faces.into_iter().find(|&f| b.face(f).is_ok());
    let (true, Some(joined)) = (b.edge(e).is_err(), survivor) else {
        return Err(SolidError::Unsupported {
            operation: OP_JOIN,
            reason: "the two faces of a seam split do not join across it",
        });
    };
    join_split_ends(k, b, joined, &ends)?;
    Ok(joined)
}

/// Face `f` of `b`, on a cylinder, with its seam turned to the ruling opposite `from`
/// ([`turn_seam`]), so that what is drawn round `from` does not cross it. Whether it was turned:
/// not where the face lies on no cylinder or `from` is on the axis.
///
/// # Errors
///
/// Those of placing the surface and of [`turn_seam`].
pub fn turn_seam_away(k: &mut Kernel, b: &mut Brep, f: FaceId, from: Point3) -> Result<bool> {
    let Some(surface) = b.face(f)?.surface.clone() else {
        return Ok(false);
    };
    let SurfaceKind::Cone(cone) = surface.kind() else {
        return Ok(false);
    };
    if !cone.is_cylinder() {
        return Ok(false);
    }
    let position = *cone.rev().position();
    let Some(at) = angle_about(&position, from) else {
        return Ok(false);
    };
    let turned = turned_by(k, &surface, &position, at + PI)?;
    turn_seam(k, b, f, turned)?;
    Ok(true)
}
