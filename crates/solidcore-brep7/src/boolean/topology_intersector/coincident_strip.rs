// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Not upstream (#15718, replacing WR-614's removal, tangency-labs/solidcore#1794): the
//! crossing line of two planar faces that lie within the intersection tolerance of each
//! other wherever both exist beside it is no event, decided from the operands' geometry
//! before the face pair is intersected.
//!
//! Two planes crossing at a small angle θ meet in a line fixed only to `tol / sin θ`.
//! The signed distance to a plane is affine in the point: zero on the crossing line,
//! growing linearly to either side. The rule is for a crossing through both faces: each
//! has an edge end strictly on either side of it, beyond the end's slack (below). Two faces that meet only along their
//! boundaries (a shared edge, from opposite sides, at any angle) have no pieces beside the
//! line to pair, and are intersected as upstream does. Take each side of the crossing.
//! When on both sides one of the two faces lies, over the whole face, within the
//! intersection tolerance of the other face's plane, then every point where both faces
//! exist beside the crossing lies within that tolerance of the other face. The two face
//! pieces form one coincident pair and the crossing is a line where two coincident pieces
//! cross within their tolerance, not a feature: the face pair makes no curve, no edge
//! definition and no vertex definitions for it ([`crossing_inside_coincident_pair`]).
//! Where both faces go on past the tolerance on one side, the crossing is an exit and
//! stays.
//!
//! Upstream makes the crossing an edge definition. Its end vertices, a tolerance or less
//! from the bounds' vertices, are picked per B-rep (`SmProtoVertex::GetFinalVertex`) and
//! never related by `SetRelationships`, so `SmMerge::MakeFaceuse` fails on the edge's
//! inconsistent vertex mates (`SM_ERR`); or its ends make a chain of points pairwise
//! within the tolerance that no vertex covers. WR-614 removed the crossing's edge
//! definition after the intersection, which left its end vertex definitions (a dangling
//! edge in each end face) and missed the crossing once the classification had read it as
//! running along the bounds; it also required the bounds to run parallel to the crossing
//! and farther from it than the tolerance. Deciding the rule up front, from the planes and
//! the faces' boundaries, removes all three.
//!
//! The decision is a certificate over the whole face, not a sample and not an assumption
//! about its shape. A face is compact, so the supremum of an affine function over it is
//! reached on its boundary (inner loops included: they are checked too, and need not be).
//! Each boundary edge lies in the convex hull of its hull points (a line's ends, a
//! B-spline's control points; tangency-labs/solidcraft#16146's enclosures, with their
//! coordinate errors). So when every hull point of every edge of the face is closer to the
//! other plane than the tolerance on that side, with its error and the distance's rounding
//! added, every point of the face is. Holes, reentrant notches and bowed edges cannot break
//! this: it bounds the face, not one edge beside the line. A face with an edge whose curve
//! has no certain hull never qualifies, and a NaN anywhere refuses. The face itself is the
//! region of its own plane its trims bound, which the edge curves follow only to the edge's
//! tolerance and their offset from that plane: both are added to each hull point's error
//! (`boundary_slack`), so a grown edge tolerance or an edge off its plane cannot hide a
//! crossing.
//!
//! The ends of a crossing that stays (not upstream; own design): the crossing is fixed
//! only to `tol / sin θ` across a strip bounded by edges of the two faces, so at each end
//! of it the crossing's end and the ends of the edges bounding the strip are one contact
//! point (docs/booleans.md, "One point or two"), though they lie farther apart than their
//! tolerances. [`strip_contacts`] reads the strip from the face pairs' curve intervals
//! before any of their proto vertices is made and declares each end a contact: the segment
//! across the strip, widened by the tolerance within which its edges cover the crossing
//! and by how far their ends lie off their offsets. The strip ends at the innermost
//! bounding edge on each side, each proved on the other face's plane over its hull.
//! Where an edge bounds the crossing on one side only (the other face goes on out of
//! tolerance), the half strip between them is such a contact too, and the crossing stays
//! an edge. A crossing inside a coincident pair never gets that far (it makes no curve);
//! the strip is read from edge-on-face curve intervals whose offsets from the crossing
//! line, and coverage of it, are bounded over each curve's certified hull
//! (`Curve::hull_points_over`), never from samples.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | `crossing_inside_coincident_pair` (crate) | none (own design) |
//! | [`strip_contacts`] (super) | none (own design) |
//! | [`seam_strip_contacts`] (super) | none (own design, #19680) |
//!
//! The strip beside a seam (not upstream; #19680): two curved faces crossing at a small
//! angle meet in a curve fixed only to the band over the sine of that angle, and where a
//! seam of one face lies within the band of the other face's surface beside the curve, the
//! strip between them lies within the band of both surfaces. The seam bounds no material,
//! so nothing else relates the curve's ends to the seam's points across the strip:
//! [`seam_strip_contacts`] declares each end of the curve and its foot on the seam one
//! contact, once the strip is proved (the seam piece within the band of the other surface,
//! the angle enclosed by the two surfaces' normal cones, the curve and the seam piece within
//! the strip's width of each other: `surface/normal_cone.rs`, `seam_strip_width`).
//!
//! Deviations: not upstream at all; always on. The planar strip rule is for planes only (two
//! planar faces whose boundary edges are lines or B-splines); the seam strip for a seam
//! piece that a plane, cylinder, sphere or extrusion holds within the band, and two
//! surfaces with a normal cone (`Surface::normal_cone_in_ball`); every other pair is
//! intersected as upstream does.
pub(crate) use ::solidcore_brep4::boolean::topology_intersector::coincident_strip::*;
pub(crate) use ::solidcore_brep5::boolean::topology_intersector::coincident_strip::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::curve::proximity::foot_on;
use crate::error::EntityRef;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::{xsect_tol3d, xsect_tol_3d_from_zones, zone_tol3d, USE_DEFAULT};
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::point_class::{object_zone_tol_3d, ClassObject, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::math::gamma;
use crate::surface::normal_cone::{may_have_normal_cones, seam_strip_width};
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;
use crate::topology::face::p2 as face_p2;
use crate::topology::proto_topology::DeclaredContact;
use crate::topology::topology_traverser::face_edges;
use crate::topology::{edge, Brep, EdgeId};

use super::p1::{can_imprint, ignore_soft, FaceIntersection};
use super::p2::IntersectorBrepP2;

/// Whether the crossing line of planar faces `fa` and `fb` (of the two operands) lies
/// inside a coincident pair of their pieces (module docs): each face crosses the line, and
/// on each side of the line one of the two faces lies, over its whole boundary, closer to
/// the other face's plane than their intersection tolerance. `false` for any face that is
/// not planar, for planes closer to parallel than `EFF_ZERO_SQRT`, and for a face that does
/// not reach both sides of the line.
///
/// # Errors
///
/// Those of the curve evaluations and the zone tolerances; cancellation.
pub fn crossing_inside_coincident_pair<O: ClassObject + 'static>(
    k: &Kernel,
    brep: &mut impl IntersectorBrepP2<O>,
    fa: O,
    fb: O,
) -> Result<bool> {
    k.check_cancelled(OP_STRIP)?;
    let (Some(pa), Some(pb)) = (plane_pos(brep, fa), plane_pos(brep, fb)) else {
        return Ok(false);
    };
    // the other plane's normal turned toward fa's, so that both measure "above" alike
    let pb = PlanePos {
        origin: pb.origin,
        unit_normal: if pa.unit_normal.dot(pb.unit_normal) < 0.0 {
            -pb.unit_normal
        } else {
            pb.unit_normal
        },
    };
    let sine = pa.unit_normal.cross(pb.unit_normal).length();
    let crossing = sine > EFF_ZERO_SQRT;
    if !crossing {
        return Ok(false);
    }
    // Each face crosses the line: a point of the face near one of its edge ends lies
    // strictly above the other face's plane and one strictly below (beyond the end's
    // `boundary_slack` and the distance's rounding). Faces that only meet the line
    // along their boundary, as two faces meeting along a shared edge from opposite sides,
    // have no piece on both sides of it: there is no coincident pair, whatever the angle.
    if !crosses_plane(k, brep, fa, pa, pb, sine)? || !crosses_plane(k, brep, fb, pb, pa, sine)? {
        return Ok(false);
    }
    let tol = xsect_tol_3d_from_zones(
        k,
        object_zone_tol_3d(k, &*brep, Some(fa))?,
        object_zone_tol_3d(k, &*brep, Some(fb))?,
    );
    // On fa, the side of the crossing a point lies on is the sign of its distance above
    // fb's plane; on fb, the sign of its distance below fa's (fa rises above fb on one
    // side of the line exactly where fb lies below fa). `flip` turns fb's into fa's sense.
    // per face, whether it lies within the tolerance above the crossing and below it
    let mut sides = [(false, false); 2];
    for (side, (face, own_plane, other_plane, flip)) in [(fa, pa, pb, 1.0), (fb, pb, pa, -1.0)]
        .into_iter()
        .enumerate()
    {
        k.check_cancelled(OP_STRIP)?;
        let Some(hulls) = boundary_hulls(k, brep, face, own_plane, sine)? else {
            continue;
        };
        let within = |sigma: f64| {
            hulls
                .iter()
                .all(|hull| hull_within_band_on_side(hull, other_plane, flip * sigma, tol))
        };
        if let Some(slot) = sides.get_mut(side) {
            *slot = (within(1.0), within(-1.0));
        }
    }
    let [(a_above, a_below), (b_above, b_below)] = sides;
    // A strip between an edge of each face: one face bounds the pair on one side of the
    // crossing and the other face on the other. A face within the tolerance of the other
    // plane on both sides by itself lies in that plane over its whole extent: the crossing
    // runs through it from edge to edge, where the faces beside it meet the other plane in
    // curves that end on the crossing, so it is an event and stays (a cube whose top lies
    // within the tolerance of a plane crossing it at 2e-6 was otherwise left with those
    // curves ending in nothing and refused as an open loop).
    Ok((a_above && b_below) || (b_above && a_below))
}

/// The hull points of every boundary edge of `face`, inner loops included, one list per
/// edge, each with a bound on how far the face's own boundary near it can be in the
/// distance to the other plane ([`boundary_slack`]: the coordinates' error, the point's
/// offset from the face's own plane `own`, and the edge's zone tolerance across the
/// crossing, `sine` being the sine of the planes' angle); `None` when the face has no edges
/// or an edge has no curve, no interval or no certain hull (a curve kind whose evaluation
/// is not its control polygon's): the face then never qualifies.
///
/// # Errors
///
/// Those of the topology walk and the zone tolerances.
fn boundary_hulls<O: ClassObject + 'static>(
    k: &Kernel,
    brep: &impl IntersectorBrepP2<O>,
    face: O,
    own: PlanePos,
    sine: f64,
) -> Result<Option<Vec<Hull>>> {
    let mut out = Vec::new();
    for edge in brep.face_edges(face)? {
        let edge_zone = object_zone_tol_3d(k, brep, Some(edge))?;
        let Some(ivl) = brep.edge_interval(edge) else {
            return Ok(None);
        };
        let Some(curve) = brep.edge_curve(edge).flatten().and_then(|c| brep.curve(c)) else {
            return Ok(None);
        };
        let Some(hull) = curve.hull_points_over(&ivl) else {
            return Ok(None);
        };
        out.push(
            hull.into_iter()
                .map(|(q, e)| (q, boundary_slack(own, sine, edge_zone, q, e)))
                .collect(),
        );
    }
    Ok((!out.is_empty()).then_some(out))
}

/// Whether `face` (on its own plane `own`) reaches strictly above `plane` and strictly
/// below it, judged at its edge ends ([`beside`]): each end is a point of the edge curve,
/// which the face's own boundary follows only to the edge's zone tolerance and the end's
/// offset from `own`, so an end counts on a side only past that slack ([`boundary_slack`],
/// `sine` being the sine of the planes' angle) and the distance's rounding. An edge end
/// that lies on the other plane within its own tolerance, as along an edge two faces
/// share, counts on neither side. The face points so found lie on both sides, and the
/// face's interior, which is connected, reaches both: the crossing line runs through it.
///
/// # Errors
///
/// Those of the topology walk, the zone tolerances and the end evaluations.
fn crosses_plane<O: ClassObject + 'static>(
    k: &Kernel,
    brep: &impl IntersectorBrepP2<O>,
    face: O,
    own: PlanePos,
    plane: PlanePos,
    sine: f64,
) -> Result<bool> {
    let (mut above, mut below) = (false, false);
    for edge in brep.face_edges(face)? {
        let (Some(curve), Some(ivl)) = (
            brep.edge_curve(edge).flatten().and_then(|c| brep.curve(c)),
            brep.edge_interval(edge),
        ) else {
            continue;
        };
        let edge_zone = object_zone_tol_3d(k, brep, Some(edge))?;
        for t in [ivl.min(), ivl.max()] {
            let q = curve.evaluate_point(k, t)?;
            let (up, down) = beside(own, plane, sine, edge_zone, q);
            above |= up;
            below |= down;
        }
        if above && below {
            return Ok(true);
        }
    }
    Ok(false)
}

/// The plane of `face` when its surface is planar with a valid normal.
fn plane_pos<O: ClassObject + 'static>(brep: &impl IntersectorBrepP2<O>, face: O) -> Option<PlanePos> {
    let srf = brep
        .face_surface(face)
        .flatten()
        .and_then(|s| brep.surface(s))?;
    let SurfaceKind::Plane(plane) = srf.kind() else {
        return None;
    };
    let pos = plane.position();
    let n = pos.z_axis();
    if !n.is_initialized() {
        return None;
    }
    let len = n.length();
    (len > EFF_ZERO).then(|| PlanePos {
        origin: pos.origin(),
        unit_normal: n / len,
    })
}

/// The contact points of the coincident strips among the face pairs' curve intervals
/// `intersections` (each a face pair, whether its surfaces coincide, its intersection and its
/// single points), before any of their proto vertices is made (module docs, "The strip's
/// ends"). Each
/// interval that will become a proto edge (its ends and middle imprintable in both B-reps,
/// its middle on no vertex) is read as an edge definition of tolerance `tol` (the manager's,
/// which a new proto edge's definition gets); for each crossing in a strip, each end of it
/// is one contact: the segment across the strip at that end, from one side's bounding edge
/// to the other's, widened by the tolerance within which the sides cover the crossing.
///
/// # Errors
///
/// Those of the curve evaluations and of the strip test; [`SolidError::InvalidInput`] for a
/// classification whose curve cannot be resolved.
pub fn strip_contacts<O: ClassObject + SolutionObject + Ord + 'static>(
    k: &Kernel,
    brep: &mut impl IntersectorBrepP2<O>,
    intersections: &[FacePairIntersection<O>],
    tol: f64,
) -> Result<Vec<DeclaredContact>> {
    k.check_cancelled(OP_STRIP_CONTACTS)?;
    let tol = zone_tol3d(k, tol);
    let mut defs = Vec::new();
    for (_, _, _, fi, _) in intersections {
        for (cc1, cc2) in fi.cc1.iter().zip(&fi.cc2) {
            let curve = cc1.curve().and_then(|c| brep.curve(c)).ok_or_else(|| {
                SolidError::invalid_input(OP_STRIP_CONTACTS, "curve handle cannot be resolved")
            })?;
            for ll in 0..cc1.size() {
                let (ci1, ci2) = (cc1.at(ll)?, cc2.at(ll)?);
                let imprintable = [ci1, ci2].iter().all(|ci| {
                    can_imprint(ci.start.point_class())
                        && can_imprint(ci.mid.point_class())
                        && can_imprint(ci.end.point_class())
                        && ci.mid.point_class() != PointClassType::Vertex
                });
                if !imprintable {
                    continue;
                }
                let ivl = ci1.interval;
                defs.push(Def {
                    id: defs.len(),
                    src: [
                        (ci1.mid.point_class(), ci1.mid.object()),
                        (ci2.mid.point_class(), ci2.mid.object()),
                    ],
                    ends: [
                        curve.evaluate_point(k, ivl.min())?,
                        curve.evaluate_point(k, ivl.max())?,
                    ],
                    hull: curve.hull_points_over(&ivl),
                    tol,
                });
            }
        }
    }
    let mut contacts = Vec::new();
    for crossing in &defs {
        k.check_cancelled(OP_STRIP_CONTACTS)?;
        let Some(strip) = in_coincident_strip(k, brep, crossing, &defs)? else {
            continue;
        };
        for end in crossing.ends {
            contacts.extend(strip.contacts_at(end));
        }
    }
    Ok(contacts)
}

/// Not upstream (#19680): the contact points a proved strip between an intersection
/// curve and a seam of one of its two faces declares (docs/booleans.md, "Seams and poles"
/// and "One point or two"). For each curve interval of a face pair and each seam edge of
/// either face (the face on both sides of it): the curve's two ends are dropped onto the
/// seam (where to look); the seam piece between the two feet, when it is a piece (a curve
/// that crosses the seam drops both ends onto one point and declares nothing), lies
/// within the band of both tolerances of the other face's surface, and the two surfaces
/// are proved to cross along the curve, so the strip between the curve and the seam is
/// proved, of the width `w` ([`seam_strip_width`]). Where each end lies within `w` of its
/// foot and the curve and the seam piece are proved within `w` of each other
/// ([`Curve::proved_together`](crate::curve::curve::Curve)), each end of the curve and its
/// foot are one contact point, the segment between them widened by the band (the system
/// zone tolerance, the curve's, plus the seam's own, at most the B-rep's): the strip's
/// end, as the planar strips declare theirs ([`strip_contacts`]). A coincident pair, a
/// face without a seam, or anything not proved declares nothing.
///
/// # Errors
///
/// The kernel's cancellation and those of the topology and curve queries.
pub fn seam_strip_contacts<O: ClassObject + SolutionObject + Ord + 'static>(
    k: &Kernel,
    brep: &impl IntersectorBrepP2<O>,
    intersections: &[FacePairIntersection<O>],
) -> Result<Vec<DeclaredContact>> {
    // the curve's own tolerance, the system zone tolerance (each body's zone tolerance
    // reads the same)
    let tol = zone_tol3d(k, USE_DEFAULT);
    let face_of = |o: O| match ClassGeometry::topology_entity(brep, o) {
        Some((b, EntityRef::Face(f))) => Some((b, f)),
        _ => None,
    };
    let mut contacts = Vec::new();
    for (f1, f2, coincident, fi, _) in intersections {
        if *coincident {
            continue;
        }
        k.check_cancelled(OP_SEAM_STRIP)?;
        let (Some((b1, g1)), Some((b2, g2))) = (face_of(*f1), face_of(*f2)) else {
            continue;
        };
        let (Some(s1), Some(s2)) = (face_p2::surface(b1, g1)?, face_p2::surface(b2, g2)?) else {
            continue;
        };
        // each face's seam edges, the face's surface and the other's
        let mut seams = Vec::new();
        for (b, g, own, crossing) in [(b1, g1, s1, s2), (b2, g2, s2, s1)] {
            for e in face_edges(b, g)? {
                if edge::face_on_both_sides(b, e, g)? {
                    seams.push((b, e, own, crossing));
                }
            }
        }
        if seams.is_empty() {
            continue;
        }
        for cc in &fi.cc1 {
            let Some(curve) = cc.curve().and_then(|c| ClassGeometry::curve(brep, c)) else {
                continue;
            };
            for ll in 0..cc.size() {
                let ivl = cc.at(ll)?.interval;
                let ordered = ivl.min() < ivl.max();
                if !ordered {
                    continue;
                }
                for &(b, e, own, crossing) in &seams {
                    contacts.extend(seam_strip_ends(k, b, e, curve, &ivl, [own, crossing], tol)?);
                }
            }
        }
    }
    Ok(contacts)
}

/// Whether `face`'s interior along `edge` lies toward the crossing line (`off` points from
/// the crossing line to `edge`, so `face`'s inward binormal at `edge`'s midpoint must dot
/// negatively with `off`).
fn faces_inward<O: ClassObject + 'static>(
    k: &Kernel,
    brep: &mut impl IntersectorBrepP2<O>,
    edge: O,
    face: O,
    off: Vec3,
) -> Result<bool> {
    let Some(eu) = brep.edge_edgeuse_of_face(edge, face)? else {
        return Ok(false);
    };
    let Some(ivl) = brep.edge_interval(edge) else {
        return Ok(false);
    };
    let Some(binorm) = ignore_soft(brep.edgeuse_evaluate_binormal(k, eu, ivl.mid()))? else {
        return Ok(false);
    };
    Ok(binorm.is_initialized() && binorm.dot(off) < 0.0)
}

/// Maximum zone tolerance of `edge`'s start and end vertices.
fn edge_end_tol<O: ClassObject + 'static>(
    k: &Kernel,
    brep: &impl IntersectorBrepP2<O>,
    edge: O,
) -> Result<f64> {
    let v0 = brep.edge_start_vertex(edge)?;
    let v1 = brep.edge_other_vertex(edge, v0)?;
    let t0 = v0
        .and_then(|v| brep.topology_tolerance(v))
        .map_or(0.0, |t| zone_tol3d(k, t));
    let t1 = v1
        .and_then(|v| brep.topology_tolerance(v))
        .map_or(0.0, |t| zone_tol3d(k, t));
    Ok(t0.max(t1))
}

/// The strip sides `face`'s boundary edges give: each edge within intersection tolerance of
/// `other_plane` ([`edge_on_plane`]) that runs parallel to and covers the crossing line
/// `(p0, dir, len)`, with `face`'s interior toward the crossing.
#[allow(clippy::too_many_arguments)]
fn face_edge_sides<O: ClassObject + 'static>(
    k: &Kernel,
    brep: &mut impl IntersectorBrepP2<O>,
    face: O,
    other_plane: PlanePos,
    other_face_tol: f64,
    p0: Point3,
    dir: Vec3,
    len: f64,
    crossing_tol: f64,
) -> Result<Vec<Side>> {
    let mut sides = Vec::new();
    for edge in brep.face_edges(face)? {
        k.check_cancelled(OP_STRIP_CONTACTS)?;
        let Some(ivl) = brep.edge_interval(edge) else {
            continue;
        };
        let (ends, hull) = {
            let Some(curve) = brep.edge_curve(edge).flatten().and_then(|c| brep.curve(c)) else {
                continue;
            };
            let Some(hull) = curve.hull_points_over(&ivl) else {
                continue;
            };
            (
                [
                    curve.evaluate_point(k, ivl.min())?,
                    curve.evaluate_point(k, ivl.max())?,
                ],
                hull,
            )
        };
        let Some(plane_tol) = edge_on_plane(
            k,
            brep,
            edge,
            &hull,
            other_plane,
            other_face_tol,
            crossing_tol,
        ) else {
            continue;
        };
        let end_tol = plane_tol + edge_end_tol(k, brep, edge)?;
        let Some((off, slack)) = band_offset(p0, dir, len, ends, &hull, crossing_tol, end_tol)
        else {
            continue;
        };
        if faces_inward(k, brep, edge, face, off)? {
            sides.push(Side {
                off,
                end_tol,
                slack,
            });
        }
    }
    Ok(sides)
}

/// The tolerance within which `edge`, enclosed by its hull points `hull`, lies on
/// `other_plane` (that of a face of zone tolerance `other_face_tol`): the intersection
/// tolerance of the edge's and the face's, at least the crossing's, when every hull point
/// is proved within it ([`PlanePos::distance_bound`]); else `None`.
fn edge_on_plane<O: ClassObject + 'static>(
    k: &Kernel,
    brep: &impl IntersectorBrepP2<O>,
    edge: O,
    hull: &[(Point3, f64)],
    other_plane: PlanePos,
    other_face_tol: f64,
    crossing_tol: f64,
) -> Option<f64> {
    let edge_tol = zone_tol3d(k, brep.topology_tolerance(edge).unwrap_or(0.0));
    let plane_tol = xsect_tol3d(k, edge_tol + other_face_tol).max(crossing_tol);
    hull.iter()
        .all(|&(q, e)| other_plane.distance_bound(q, e) <= plane_tol)
        .then_some(plane_tol)
}

/// The strip about `crossing`, a face/face edge definition of two planes (module docs): the
/// sides given by edge-on-face definitions in `defs` (an edge of either face within
/// tolerance of the other plane, parallel to and covering the crossing, the face's interior
/// toward it), and the two sides that close it when edges of the two faces bound it on both
/// sides; `None` when there is no such side.
fn in_coincident_strip<O: ClassObject + 'static, I: PartialEq>(
    k: &Kernel,
    brep: &mut impl IntersectorBrepP2<O>,
    crossing: &Def<O, I>,
    defs: &[Def<O, I>],
) -> Result<Option<Strip>> {
    let [(PointClassType::Face, Some(fa)), (PointClassType::Face, Some(fb))] = crossing.src else {
        return Ok(None);
    };
    let (Some(pa), Some(pb)) = (plane_pos(brep, fa), plane_pos(brep, fb)) else {
        return Ok(None);
    };
    let [p0, p1] = crossing.ends;
    let axis = p1 - p0;
    let len = axis.length();
    if len <= crossing.tol {
        return Ok(None);
    }
    let dir = axis / len;
    // the crossing itself runs within its tolerance of its chord over its whole interval
    let Some(crossing_hull) = crossing.hull.as_deref() else {
        return Ok(None);
    };
    if !crossing_hull
        .iter()
        .all(|&(q, e)| offset_bound(p0, dir, Vec3::ZERO, q, e) <= crossing.tol)
    {
        return Ok(None);
    }
    let fa_tol = zone_tol3d(k, brep.topology_tolerance(fa).unwrap_or(0.0));
    let fb_tol = zone_tol3d(k, brep.topology_tolerance(fb).unwrap_or(0.0));
    let mut def_on_fb: Vec<Side> = Vec::new();
    let mut def_on_fa: Vec<Side> = Vec::new();
    for def in defs.iter().filter(|d| d.id != crossing.id) {
        let edge_side = match def.src {
            [(PointClassType::Edge, Some(e)), (PointClassType::Face, Some(f))]
                if f == fb && brep.edge_is_connected_to_face(e, fa)? =>
            {
                Some((true, e, fa))
            }
            [(PointClassType::Face, Some(f)), (PointClassType::Edge, Some(e))]
                if f == fa && brep.edge_is_connected_to_face(e, fb)? =>
            {
                Some((false, e, fb))
            }
            _ => None,
        };
        let Some((is_a_on_fb, edge, owner_face)) = edge_side else {
            continue;
        };
        let Some(hull) = def.hull.as_deref() else {
            continue;
        };
        // the edge lies on the other face's plane over the whole interval, by its hull, as
        // a face edge must to bound the strip ([`face_edge_sides`])
        let (other_plane, other_face_tol) = if is_a_on_fb {
            (pb, fb_tol)
        } else {
            (pa, fa_tol)
        };
        if edge_on_plane(
            k,
            brep,
            edge,
            hull,
            other_plane,
            other_face_tol,
            crossing.tol,
        )
        .is_none()
        {
            continue;
        }
        let end_tol = crossing.tol.max(def.tol) + edge_end_tol(k, brep, edge)?;
        let Some((off, slack)) = band_offset(p0, dir, len, def.ends, hull, crossing.tol, end_tol)
        else {
            continue;
        };
        if !faces_inward(k, brep, edge, owner_face, off)? {
            continue;
        }
        let side = Side {
            off,
            end_tol,
            slack,
        };
        if is_a_on_fb {
            def_on_fb.push(side);
        } else {
            def_on_fa.push(side);
        }
    }
    if def_on_fb.is_empty() && def_on_fa.is_empty() {
        return Ok(None);
    }
    // the half strips: only the innermost sides bound anything beside the crossing
    let all: Vec<Side> = def_on_fa.iter().chain(&def_on_fb).copied().collect();
    let mut strip = Strip {
        sides: all
            .iter()
            .filter(|s| is_innermost(s, &all))
            .copied()
            .collect(),
        closed: closing_pair(&def_on_fb, &def_on_fa, &[]),
    };
    if strip.closed.is_some() {
        return Ok(Some(strip));
    }
    // an edge of fa's own boundary on fb's plane closes it against an fb edge on fa, and
    // an edge of fb's against an fa edge on fb; every definition still counts as between
    for (face, other_plane, other_face_tol, opposite, rest) in [
        (fa, pb, fb_tol, &def_on_fa, &def_on_fb),
        (fb, pa, fa_tol, &def_on_fb, &def_on_fa),
    ] {
        if opposite.is_empty() {
            continue;
        }
        let own = face_edge_sides(
            k,
            brep,
            face,
            other_plane,
            other_face_tol,
            p0,
            dir,
            len,
            crossing.tol,
        )?;
        if let Some(pair) = closing_pair(&own, opposite, rest) {
            strip.closed = Some(pair);
            return Ok(Some(strip));
        }
    }
    Ok(Some(strip))
}
