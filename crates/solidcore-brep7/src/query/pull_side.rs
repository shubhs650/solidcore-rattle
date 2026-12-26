// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::pull_side` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::query::pull_side::*;

use crate::error::ErrorClass;
use crate::geom::extent3d::Extent3d;
use crate::geom::tol::{brep_zone_tol_3d, xsect_tol_3d_from_zones, zone_tol3d, SmallTopoType};
use crate::query::api_queries::{
    brep_bounding_box, closest_to_members, face_normal_at_uv, face_parameters_at_point, Probe,
};
use crate::query::brep::{face_hits, Ray};
use crate::query::face_normal_angle::{
    normal_angle_interval_on_arc, normal_angle_past, NormalPast,
};
use crate::query::same_surface::{same_surface, Analytic};
use crate::topology::face::p2::outer_faceuse;
use crate::topology::topology_traverser::face_edges;
use crate::{Brep, BrepId, FaceId, Kernel, Point3, Result, SolidError, Vec3};

/// The faces of `faces` (a body's, with their surfaces) in the plane `pull` starts from, as
/// [`faces_on_plane`] finds them over the body's box, by the way each faces ([`InPlane`]): its
/// outward normal at its point nearest its plane's given point, exactly from its surface. `None`
/// for a pull with no direction or a number that is not finite. A cancel stops it between
/// faces.
///
/// # Errors
///
/// Those of the body's box ([`brep_bounding_box`]), of the closest point and normal on a face
/// (where the kernel finds no answer about the geometry, the face is [`InPlane::unread`]), and a
/// cancel.
pub fn faces_in_plane(
    k: &mut Kernel,
    b: &mut Brep,
    faces: &[Face],
    pull: &Pull,
) -> Result<Option<InPlane>> {
    let Some(pull) = pull.unit() else {
        return Ok(None);
    };
    let region = brep_bounding_box(k, b, false)?;
    let parting = Analytic::Plane {
        point: pull.origin,
        normal: pull.direction,
    };
    let mut out = InPlane::default();
    for face in faces {
        k.check_cancelled(OP)?;
        let Some(plane @ Analytic::Plane { point, .. }) = face.surface.as_ref() else {
            continue;
        };
        if !same_plane(plane, &parting, pull.on_plane, &region) {
            continue;
        }
        let along = normal_near(k, b, face.face, *point)?.map(|(_, n)| n.dot(pull.direction));
        match along {
            Some(d) if d > 0.0 => out.along += 1,
            Some(d) if d < 0.0 => out.against += 1,
            _ => out.unread += 1,
        }
    }
    Ok(Some(out))
}

/// A point of face `f` of `b` and the outward normal there, both exact: the face's point
/// nearest `near`, by the kernel's minimum-distance solve. `None` where the kernel can't say.
fn normal_near(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    near: Point3,
) -> Result<Option<(Point3, Vec3)>> {
    let Some(found) = answer(closest_to_members(
        k,
        b,
        BrepId::from_index(0),
        &[f],
        &[],
        Probe::Point(near),
    ))?
    else {
        return Ok(None);
    };
    let at = found.on_members;
    Ok(normal_at(k, b, f, at)?.map(|normal| (at, normal)))
}

/// Whether face `f`, on the plane through `point`, faces back at the plane `pull` starts from
/// with material between them ([`Catch::Overhang`]).
fn overhangs(k: &mut Kernel, b: &mut Brep, f: FaceId, point: Point3, pull: &Pull) -> Result<bool> {
    let p = pull.direction;
    let Some((at, outward)) = normal_near(k, b, f, point)? else {
        return Ok(false);
    };
    if outward.dot(p) > -1.0 + SQUARE {
        return Ok(false);
    }
    // the face must lie on the pull's side of the plane, off it
    if pull.height(at) <= pull.on_plane {
        return Ok(false);
    }
    // The ray starts on the face itself, so a floor however close under it is ahead of it. The
    // face's own surface faces back at the plane, so the floor test below (a normal facing up)
    // never takes it. Where the start lies on the face's edge, the faces meeting there are hits
    // at the same point and distance as the face's own ([`face_hits`]), however exactly it was
    // solved: a hit counts only past the face's own, by `touch` (the body's scale for a point on
    // two faces at once), so they never read as a floor under it.
    let touch = (pull.size * 1e-9).max(1e-9);
    let Ok(ray) = Ray::new(at, -p) else {
        return Ok(false);
    };
    let Some(hits) = answer(face_hits(k, b, ray))? else {
        return Ok(false);
    };
    // the face's own hit, where the ray starts (a plane is met once)
    let own = hits
        .iter()
        .filter(|h| h.face == f)
        .map(|h| h.distance)
        .fold(0.0_f64, f64::max);
    // A floor counts wherever the ray meets it between the face and the plane: judged by its
    // height above the plane, so one just behind the plane is not a floor.
    for h in hits {
        if h.distance > own + touch
            && h.face != f
            && pull.height(h.point) > pull.on_plane
            && normal_at(k, b, h.face, h.point)?.is_some_and(|n| n.dot(p) > 1e-6)
        {
            return Ok(true);
        }
    }
    Ok(false)
}

/// For face `f` on the cylinder (`origin`, `axis`, `radius`) whose axis is square to the pull:
/// a hole or an inside round (the material lies outside it), or an outside cylinder with part
/// of it facing straight back at the plane ([`Catch`]).
fn across_the_pull(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    (origin, axis, radius): (Point3, Vec3, f64),
    p: Vec3,
) -> Result<Catch> {
    let Some(axis) = unit(axis) else {
        return Ok(Catch::Free);
    };
    let Some((at, normal)) = normal_near(k, b, f, origin)? else {
        return Ok(Catch::Free);
    };
    let off = at - origin;
    let out = off - axis * off.dot(axis);
    let facing = normal.dot(out);
    if facing < 0.0 {
        return Ok(Catch::Hole);
    }
    let cross = p - axis * p.dot(axis);
    let len = cross.length();
    if !(facing > 0.0 && len > 0.0) {
        return Ok(Catch::Free);
    }
    let back = origin + axis * off.dot(axis) - cross * (radius / len);
    let Some((on, n)) = normal_near(k, b, f, back)? else {
        return Ok(Catch::Free);
    };
    Ok(
        if (on - back).length() < 1e-7 * radius.max(1.0) && n.dot(p) < 0.0 {
            Catch::FacesBack
        } else {
            Catch::Free
        },
    )
}

/// For face `f` on the cylinder (`origin`, `axis`) whose axis runs at a slant to the pull (neither
/// along nor square to it): a hole or an inside round ([`Catch::Hole`], the material outside it),
/// else nothing found.
fn slanted_hole(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    (origin, axis): (Point3, Vec3),
) -> Result<Catch> {
    let Some(axis) = unit(axis) else {
        return Ok(Catch::Free);
    };
    let Some((at, normal)) = normal_near(k, b, f, origin)? else {
        return Ok(Catch::Free);
    };
    let off = at - origin;
    let out = off - axis * off.dot(axis);
    Ok(if normal.dot(out) < 0.0 {
        Catch::Hole
    } else {
        Catch::Free
    })
}

/// The facts about each face of `faces` (the body's faces in the record's order) against
/// `pull`, in that order ([`FaceFacts`]).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a pull with no direction, a number that is not finite, or
/// a negative size or distance from the plane; a cancelled call, and those of the kernel's
/// proved normal-angle interval ([`normal_angle_interval_on_arc`]), of the body's box
/// ([`brep_bounding_box`]) and of the faces' edges, other than where the kernel finds no
/// answer about the geometry (then the fact reads as none: for the box, no face has a plane
/// id).
pub fn faces_on_side(
    k: &mut Kernel,
    b: &mut Brep,
    faces: &[Face],
    pull: &Pull,
) -> Result<Vec<FaceFacts>> {
    let Some(pull) = pull.unit() else {
        return Err(SolidError::invalid_input(
            OP,
            "a pull with no direction or a number not finite",
        ));
    };
    let pull = &pull;
    let p = pull.direction;
    // how far apart two faces may be and still lie on one plane: the record's tangency scale,
    // from the body's size rather than its place
    let plane_tol = 1e-7 * pull.size.max(1.0);
    // the box the faces' planes are compared over; with none, no face shares a plane id
    let region = answer(brep_bounding_box(k, b, false))?;
    let surfaces: Vec<Option<Analytic>> = faces.iter().map(|f| f.surface).collect();
    let planes = match region.as_ref() {
        Some(region) => plane_groups(k, &surfaces, plane_tol, region)?,
        None => vec![None; surfaces.len()],
    };
    let mut out = Vec::new();
    for (i, face) in faces.iter().enumerate() {
        // the pair scans below are over every face: a cancel stops them between faces
        k.check_cancelled(OP)?;
        let surface = face.surface.as_ref();
        let lie = lie(surface, pull);
        let normals = interval(k, b, face.face, p)?;
        let catch = match surface {
            Some(&Analytic::Plane { point, .. })
                if lie == Lie::Across && overhangs(k, b, face.face, point, pull)? =>
            {
                Catch::Overhang
            }
            Some(&Analytic::Cylinder {
                origin,
                axis,
                radius,
            }) if across(axis, p) => across_the_pull(k, b, face.face, (origin, axis, radius), p)?,
            Some(&Analytic::Cylinder { origin, axis, .. }) if !along(axis, p) => {
                slanted_hole(k, b, face.face, (origin, axis))?
            }
            _ => Catch::Free,
        };
        let mut tangents = Vec::new();
        if let Some(a) = surface {
            for (j, other) in faces.iter().enumerate() {
                // two planes are never tangent: skipped before the test
                let both_planes = matches!(
                    (a, &other.surface),
                    (Analytic::Plane { .. }, Some(Analytic::Plane { .. }))
                );
                if j == i || both_planes || !other.surface.as_ref().is_some_and(|s| tangent(a, s)) {
                    continue;
                }
                tangents.push(Tangent {
                    face: j,
                    shares_edge: share_an_edge(b, face.face, other.face)?,
                });
            }
        }
        let plane = planes.get(i).copied().flatten();
        let full_round = full_round(&met(&surfaces, i, &tangents), i);
        out.push(FaceFacts {
            lie,
            shape: shape(surface),
            normals,
            catch,
            tangent: tangents,
            plane,
            full_round,
        });
    }
    // A round the kernel keeps in pieces (a cylinder split at its seam) meets each of its ends
    // with another piece: whether it is a full round is read over all of them.
    if let Some(region) = region.as_ref() {
        let tangents: Vec<Vec<Tangent>> = out.iter().map(|f| f.tangent.clone()).collect();
        for (i, facts) in out.iter_mut().enumerate() {
            k.check_cancelled(OP)?;
            let Some(Some(a @ Analytic::Cylinder { .. })) = surfaces.get(i) else {
                continue;
            };
            if facts.full_round {
                continue;
            }
            // the other faces on its cylinder that it meets along an edge (its seam); a
            // surface `same_surface` refuses (a number not finite, a zero axis) is no piece of it
            let mut pieces = Vec::new();
            for (j, other) in surfaces.iter().enumerate() {
                let same = j != i
                    && matches!(other, Some(b @ Analytic::Cylinder { .. }) if matches!(same_surface(a, b, plane_tol, region), Ok(true)));
                if let (true, Some(fi), Some(fj)) = (same, faces.get(i), faces.get(j)) {
                    if share_an_edge(b, fi.face, fj.face)? {
                        pieces.push(j);
                    }
                }
            }
            if !pieces.is_empty() {
                facts.full_round = full_round_in_pieces(&surfaces, i, &pieces, &tangents);
            }
        }
    }
    Ok(out)
}
