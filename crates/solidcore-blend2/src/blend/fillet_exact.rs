// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_exact` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_exact::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_exact::class::{
    across, circle_offset_meridian, classify_faces, coaxial, curve_crosses_quadric, curves_cross,
    inscribed_radius, lines_meet, meet, meridians_cross, pair_plane_form, point_and_normal, OP,
};
pub(crate) use crate::blend::fillet_exact::class::{
    arc_section_implicit, chord_implicit, circle_chord_feet, circle_chord_implicit, class_surface,
    classify_ball_on_collapsed_offset, classify_blend_spine, classify_supports, BlendQuadric,
    BlendSpine, ClassInputs, ExactBlend, QuadricKind,
};
use crate::blend::fillet_geom::p1::{FilletBrep, FilletGeomId};
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::error::blend::{BlendFailure, BlendInput};
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::vector2d::Point2;
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::knots::Side;
use crate::surface::procedural_blend::exact::{ExactClass, ExactRound};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::{Brep, EdgeId, FaceId};

pub(crate) use solidcore_kernel::blend::fillet_exact::class;
pub(crate) use solidcore_kernel::blend::fillet_exact::rational;

/// Not the fork (solidcore #2652): a face's bending toward the ball at `uv`, read from its
/// geometry: the point, the unit normal toward the ball (the side `off`, the ball centre's
/// signed offset along the face's normal, is on), the principal curvatures toward the ball
/// (larger first: the roots of `(L - kE)(N - kG) - (M - kF)^2`) and the unit principal
/// direction of the larger. `None` at a pole (`Su x Sv = 0`) or where that direction is not
/// defined (an umbilic).
///
/// # Errors
///
/// Those of the evaluation.
pub fn bending_toward_ball(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    off: f64,
) -> Result<Option<Bending>> {
    use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
    let flags = EvaluateFlags {
        u_side: Side::Left,
        v_side: Side::Left,
        only_upper_half: true,
        non_zero_tangents: false,
    };
    let d = surface.evaluate(k, uv, 2, 2, flags)?;
    let at = |i: usize, j: usize| d.get(i).and_then(|row| row.get(j)).copied();
    let (Some(s), Some(sv), Some(svv), Some(su), Some(suv), Some(suu)) =
        (at(0, 0), at(0, 1), at(0, 2), at(1, 0), at(1, 1), at(2, 0))
    else {
        return Ok(None);
    };
    let m = su.cross(sv);
    let dl = m.length();
    // (a NaN length is a pole too) (T-7758) so is a point where one partial vanishes against
    // the other, as on a boundary that collapses to a point (the end of a chamfer that pinches
    // out where its faces meet tangentially): there `|Su x Sv|` is about `|Su| |Sv|` however
    // small `Sv` is, so the test against their product alone misses it, and the curvatures
    // read from the rounding noise of `Sv` (about 1e14 here) name a face far narrower than the
    // ball
    let (lu, lv) = (su.length(), sv.length());
    let scale = lu.max(lv);
    if dl.is_nan() || dl <= EFF_ZERO * lu * lv || dl <= EFF_ZERO * scale * scale || dl <= 0.0 {
        return Ok(None);
    }
    let n = m * ((if off < 0.0 { -1.0 } else { 1.0 }) / dl);
    let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
    let (l, mm, nn) = (suu.dot(n), suv.dot(n), svv.dot(n));
    let a = l * nn - mm * mm;
    let b = e * nn + g * l - 2.0 * f * mm;
    let c = e * g - f * f;
    let disc = b * b - 4.0 * a * c;
    let root = (if disc > 0.0 { disc } else { 0.0 }).sqrt();
    let (k_max, k_min) = ((b + root) / (2.0 * c), (b - root) / (2.0 * c));
    // the principal direction of k_max, from the larger row of II - k I
    let r0 = (l - k_max * e, mm - k_max * f);
    let r1 = (mm - k_max * f, nn - k_max * g);
    let (p, q) = if r0.0.abs() + r0.1.abs() >= r1.0.abs() + r1.1.abs() {
        r0
    } else {
        r1
    };
    let Ok(bending) = (su * (-q) + sv * p).unitize() else {
        return Ok(None);
    };
    Ok(Some(Bending {
        point: s,
        normal: n,
        k_max,
        k_min,
        direction: bending,
    }))
}

/// [`bending_toward_ball`]'s answer.
#[derive(Debug, Clone, Copy)]
pub struct Bending {
    pub point: Point3,
    /// The unit normal toward the ball.
    pub normal: Vec3,
    /// The larger principal curvature toward the ball.
    pub k_max: f64,
    /// The smaller.
    pub k_min: f64,
    /// The unit principal direction of `k_max`.
    pub direction: Vec3,
}

/// Not the fork (solidcore #2652): the offset by the ball (`off`) of a face of no natural
/// quadric at `uv` where its larger radius of curvature toward the ball is the ball's
/// (within `tol`): its focal curve's tangent line through the ball's centre there
/// ([`QuadricKind::Line`], along the face's other principal direction), or the centre
/// ([`QuadricKind::Point`]) where both are. `None` where the offset does not collapse
/// there.
///
/// # Errors
///
/// Those of the evaluation.
pub fn focal_offset(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    off: f64,
    tol: f64,
) -> Result<Option<BlendQuadric>> {
    let Some(Bending {
        point: s,
        normal: n,
        k_max,
        k_min,
        direction: bending,
    }) = bending_toward_ball(k, surface, uv, off)?
    else {
        return Ok(None);
    };
    let radius = off.abs();
    if k_max.is_nan() || k_max <= 0.0 || (1.0 / k_max - radius).abs() > tol {
        return Ok(None);
    }
    let centre = s + n * radius;
    if k_min > 0.0 && (1.0 / k_min - radius).abs() <= tol {
        return Ok(Some(BlendQuadric {
            kind: QuadricKind::Point,
            point: centre,
            ..BlendQuadric::default()
        }));
    }
    let Ok(dir) = n.cross(bending).unitize() else {
        return Ok(None);
    };
    Ok(Some(BlendQuadric {
        kind: QuadricKind::Line,
        point: centre,
        dir,
        ..BlendQuadric::default()
    }))
}

/// Not the fork (solidcore #2652): how a face of no natural quadric matches a ball of
/// radius `|off|` along an edge (`curve` over `ivl`, on the face): [`EdgeMatch::Full`] where
/// its larger radius of curvature toward the ball is the ball's (within `tol`) at each of
/// [`EDGE_STATIONS`]` + 1` stations, [`EdgeMatch::Partial`] with its least radius there where
/// that holds at some stations only or the radius crosses the ball's between two,
/// [`EdgeMatch::None`] otherwise (or where a station does not drop onto the face).
///
/// Not the fork (solidcraft #23594): given `contacts` (the caller solves them where the
/// edge's points find the zone open), a station is read where the ball touches the face, its
/// section's contact on the face (the face's `face`-th, at the station's index), as Lukács's
/// enclosure check reads it (`docs/generic-blend.md` §3.3). The face's radius on the edge
/// itself is not where the ball rolls: a face that bends tighter than the ball just at the
/// edge (a wave's crest), on the strip the round takes away, has no offset collapsing under
/// the ball. A station without a section (a face as wide as the ball, whose offset
/// collapses, has none: #16768's `BallCheck::Collapsed`), or whose bending does not read at
/// the contact, is read at the edge's point, as before.
///
/// # Errors
///
/// Those of the evaluations and the drops.
pub fn edge_match(
    k: &Kernel,
    surface: &Surface,
    curve: &crate::curve::curve::Curve,
    ivl: crate::geom::extent1d::Extent1d,
    off: f64,
    tol: f64,
    contacts: &[Option<[Point2; 2]>],
    face: usize,
) -> Result<EdgeMatch> {
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;
    const STATIONS: u32 = EDGE_STATIONS;
    let radius = off.abs();
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let (mut all, mut some, mut crosses) = (true, false, false);
    let mut side = 0.0_f64;
    let mut least = BIG_DOUBLE;
    for i in 0..=STATIONS {
        let v = curve.evaluate_point(k, ivl.evaluate(f64::from(i) / f64::from(STATIONS)))?;
        let dropped =
            surface.drop_point::<NoObject>(k, v, &domain, &DropPointOptions::default())?;
        if !dropped.success {
            return Ok(EdgeMatch::None);
        }
        // (solidcraft #23594) where the ball touches the face, else (no section there, or no
        // bending read at the contact) the edge's point
        let at_contact = match contact_uv(contacts, i as usize, face) {
            Some(uv) => bending_toward_ball(k, surface, uv, off)?,
            None => None,
        };
        let bending = match at_contact {
            Some(b) => Some(b),
            None => bending_toward_ball(k, surface, dropped.result_uv, off)?,
        };
        let rho = match bending {
            Some(b) if b.k_max > 0.0 => 1.0 / b.k_max,
            _ => BIG_DOUBLE,
        };
        least = least.min(rho);
        if (rho - radius).abs() <= tol {
            some = true;
            continue;
        }
        all = false;
        let here = if rho < radius { -1.0 } else { 1.0 };
        #[allow(clippy::float_cmp)] // the +-1 signs
        if side != 0.0 && here != side {
            crosses = true;
        }
        side = here;
    }
    Ok(if all {
        EdgeMatch::Full
    } else if some || crosses {
        EdgeMatch::Partial(least)
    } else {
        EdgeMatch::None
    })
}

/// The steps of the edge's parameter [`edge_match`] reads a face at (its stations: the ends
/// and the 15 points between, equally spaced), for the ball's contacts the caller solves
/// there.
pub const EDGE_STATIONS: u32 = 16;

/// The ball's contact on face `face` at station `station` of `contacts` (solidcraft #23594),
/// `None` where none was solved there.
pub fn contact_uv(contacts: &[Option<[Point2; 2]>], station: usize, face: usize) -> Option<Point2> {
    contacts
        .get(station)
        .copied()
        .flatten()
        .and_then(|c| c.get(face).copied())
}

/// The face's collapsed offset at `uv` ([`focal_offset`]) with its bending toward the ball
/// there, `None` where either reads nothing.
///
/// # Errors
///
/// Those of the evaluation.
pub fn focal_at(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    off: f64,
    tol: f64,
) -> Result<Option<(BlendQuadric, Bending)>> {
    Ok(focal_offset(k, surface, uv, off, tol)?.zip(bending_toward_ball(k, surface, uv, off)?))
}

/// [`edge_match`]'s answer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum EdgeMatch {
    /// The face is as wide as the ball along the whole edge.
    Full,
    /// Along part of it, the face's least radius of curvature toward the ball given.
    Partial(f64),
    /// Nowhere.
    None,
}

/// The conic of a [`BlendSpine::ConicPair`] on which the edge lies (solidcore #2952). The
/// two conics cross where the two faces touch, so a station there lies on both and does not
/// tell them apart: the spine is then read off the edge. The faces meet in their own pair of
/// conics, in planes of the same normals as the offsets' (they depend on the axes alone),
/// and `mid`, the edge's middle, lies on one of those.
pub fn pair_plane_of_edge(blend: &mut ExactBlend, mid: Point3, tol: f64) {
    let [a, b] = blend.offsets;
    let Some(c) = lines_meet(a.point, a.dir, b.point, b.dir, tol) else {
        return;
    };
    let rho = 0.5 * (inscribed_radius(&a, c) + inscribed_radius(&b, c));
    let [fa, fb] = blend.faces;
    let rho_faces = 0.5 * (inscribed_radius(&fa, c) + inscribed_radius(&fb, c));
    let off = |sign: f64| {
        pair_plane_form(&blend.faces, rho_faces, sign)
            .map_or(BIG_DOUBLE, |(n, k, len)| (n.dot(mid - c) - k).abs() / len)
    };
    let sign = if off(1.0) <= off(-1.0) { 1.0 } else { -1.0 };
    if let Some((n, k, len)) = pair_plane_form(&blend.offsets, rho, sign) {
        let normal = n * (1.0 / len);
        blend.point = c + normal * (k / len);
        blend.dir = normal;
    }
}

/// Not the fork (#17263): the ball's centre of a circle spine in the half-plane through the
/// axis and `near`: the crossing of the offsets' meridians nearest `near` (as
/// [`class_surface`]'s torus takes it), turned into that half-plane. `None` for a blend
/// that is not a circle spine, `near` on the axis, an offset with no meridian and offsets
/// whose meridians do not cross.
#[must_use]
pub fn circle_spine_station(blend: &ExactBlend, near: Point3) -> Option<Point3> {
    if blend.spine != BlendSpine::Circle {
        return None;
    }
    let (a, d) = (blend.point, blend.dir);
    let ma = circle_offset_meridian(blend, 0, a, d)?;
    let mb = circle_offset_meridian(blend, 1, a, d)?;
    let w = near - a;
    let radial = across(w, d);
    let at = Point2::new(radial.length(), w.dot(d));
    let radial = radial.unitize().ok()?;
    let dist = |x: &Point2| det::hypot(x.x - at.x, x.y - at.y);
    let spine = meridians_cross(ma, mb)
        .into_iter()
        .filter(|x| x.x >= 0.0)
        .min_by(|x, y| dist(x).total_cmp(&dist(y)))?;
    Some(a + d * spine.y + radial * spine.x)
}

/// [`ball_zone_open_at_an_end`]'s refusal: the radius named (the face's) and whether the
/// face is as wide as the ball along part of the edge only (solidcore #2652), not along the
/// whole edge with the zone open at an end.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CollapsedOffset {
    /// The face's radius of curvature toward the ball: its radius, or (partial) its least
    /// along the edge.
    pub radius: f64,
    /// Whether the face is as wide as the ball along part of the edge only.
    pub partial: bool,
}

/// Classification of a constant ball's collapsed offset zone along an open edge
/// ([`ball_zone_state`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CollapsedBallZone {
    /// No offset collapses in a form this check classifies (or the edge is closed).
    Unclassified,
    /// The collapsed offset's zone is open at an end of the edge, or partial along it.
    Open(CollapsedOffset),
    /// An open edge whose collapsed offset crosses the other surface quadric in one fixed
    /// point and whose zone closes at both ends (`#2403` corner ball).
    ClosedPointBall,
}

/// Not the fork's (#18190): whether a ball touching a face whose offset is `other` (not
/// collapsed: a plane, sphere, cylinder or cone) touches it at one point, the foot of its
/// centre, and its centre on a collapsed offset is found in closed form ([`fixed_centre`]).
pub fn touches_at_one_point(other: &BlendQuadric) -> bool {
    matches!(
        other.kind,
        QuadricKind::Plane | QuadricKind::Sphere | QuadricKind::Cylinder | QuadricKind::Cone
    )
}

/// Not the fork's (#18190, #17379): the fixed centre of a ball whose offset of one face is
/// `collapsed` (a point, a line, or a circle: a torus's centre circle) and of the other `other`
/// (a plane, sphere, cylinder, cone, or (solidcore #3650) a second line or circle,
/// [`curves_cross`]): that point, or where the curve crosses `other`, nearest `near`. `None`
/// where they do not cross transversally.
pub fn fixed_centre(
    collapsed: &BlendQuadric,
    other: &BlendQuadric,
    near: Point3,
    tol: f64,
) -> Option<Point3> {
    match collapsed.kind {
        QuadricKind::Point => Some(collapsed.point),
        QuadricKind::Line | QuadricKind::Circle
            if matches!(other.kind, QuadricKind::Line | QuadricKind::Circle) =>
        {
            curves_cross(collapsed, other, near, tol)
        }
        QuadricKind::Line => {
            // in a frame at the line's point, so `other`'s implicit constant is read from its
            // own place relative to the line, not from a world origin far away
            let (p, d) = (collapsed.point, collapsed.dir);
            let mut local = *other;
            local.point = other.point - p;
            let (a, b, c) = local.implicit();
            let times = |x: Vec3| {
                let [r0, r1, r2] = a;
                Vec3::new(
                    r0[0] * x.x + r0[1] * x.y + r0[2] * x.z,
                    r1[0] * x.x + r1[1] * x.y + r1[2] * x.z,
                    r2[0] * x.x + r2[1] * x.y + r2[2] * x.z,
                )
            };
            // qa t^2 + 2 qb t + qc = 0 for x = t d (the line's point at the frame's origin)
            let qa = d.dot(times(d));
            let qb = b[0] * d.x + b[1] * d.y + b[2] * d.z;
            let qc = c;
            let roots = if qa == 0.0 {
                if qb == 0.0 {
                    return None;
                }
                [-qc / (2.0 * qb); 2]
            } else {
                let disc = qb * qb - qa * qc;
                if disc < 0.0 {
                    return None;
                }
                let s = disc.sqrt();
                [(-qb - s) / qa, (-qb + s) / qa]
            };
            roots
                .into_iter()
                .map(|t| p + d * t)
                .min_by(|x, y| x.distance(near).total_cmp(&y.distance(near)))
        }
        QuadricKind::Circle => {
            let mut reach = tol.max(collapsed.radius);
            for x in [collapsed, other] {
                if x.kind != QuadricKind::Plane {
                    reach = reach.max(near.distance(x.point));
                }
            }
            let ang_tol = tol / reach.max(tol);
            if other.kind == QuadricKind::Plane {
                let w = across(other.dir, collapsed.dir);
                let w_len = w.length();
                if w_len <= EFF_ZERO_SQRT || collapsed.radius <= EFF_ZERO {
                    return None;
                }
                let cos_t =
                    (other.point - collapsed.point).dot(other.dir) / (collapsed.radius * w_len);
                if cos_t.abs() >= 1.0 {
                    return None;
                }
                let sin_t = (1.0 - cos_t * cos_t).sqrt();
                if w_len * sin_t <= ang_tol {
                    return None;
                }
                let e1 = w * (1.0 / w_len);
                let e2 = collapsed.dir.cross(e1);
                let p0 = collapsed.point + (e1 * cos_t + e2 * sin_t) * collapsed.radius;
                let p1 = collapsed.point + (e1 * cos_t - e2 * sin_t) * collapsed.radius;
                return Some(if p0.distance(near) <= p1.distance(near) {
                    p0
                } else {
                    p1
                });
            }
            let p = curve_crosses_quadric(collapsed, other, near, ang_tol)?;
            (other.distance(p) <= tol && collapsed.distance(p) <= tol).then_some(p)
        }
        _ => None,
    }
}

/// Not the fork's (#18190): the faces at the edge `e`'s end `at` (its vertex) other than the
/// edge's own, that the edge crosses there (`along`, its unit tangent, not square to the
/// face's normal at `at`: the face is not tangent to the edge, as it is at a smooth end): an
/// edge ends on such a face, and a round along it ends in that face, not in the plane square
/// to the edge. `None` where the end's point does not drop onto one of them (not judged).
///
/// # Errors
///
/// Those of the topology lookups, the drops and the evaluations.
pub fn side_faces_crossed(
    k: &Kernel,
    b: &Brep,
    e: EdgeId,
    at: Point3,
    along: Vec3,
    tol: f64,
) -> Result<Option<Vec<FaceId>>> {
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;
    use crate::topology::{edge, vertex};
    let own = edge::faces(b, e, None)?;
    let (start, end) = edge::start_end_vertices(b, e)?;
    let mut crossed = Vec::new();
    for v in [start, end].into_iter().flatten() {
        if vertex::point(b, v)?.distance(at) > tol {
            continue;
        }
        for f in vertex::faces(b, v)? {
            if own.contains(&f) || crossed.contains(&f) {
                continue;
            }
            let Some(surface) = b.face(f)?.surface.as_ref() else {
                return Ok(None);
            };
            let domain = surface.natural_uv_domain_with_nurb(k)?;
            let dropped =
                surface.drop_point::<NoObject>(k, at, &domain, &DropPointOptions::default())?;
            if !dropped.success {
                return Ok(None);
            }
            let (_, n) = point_and_normal(k, surface, dropped.result_uv)?;
            if n.dot(along).abs() > EFF_ZERO_SQRT {
                crossed.push(f);
            }
        }
    }
    Ok(Some(crossed))
}

/// Not the fork's (#18190): whether every face of `faces` holds `point` (its surface passes
/// within `tol` of it); `None` where the point does not drop onto one (not judged).
///
/// # Errors
///
/// Those of the topology lookups, the drops and the evaluations.
pub fn faces_hold(
    k: &Kernel,
    b: &Brep,
    faces: &[FaceId],
    point: Point3,
    tol: f64,
) -> Result<Option<bool>> {
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;
    for &f in faces {
        let Some(surface) = b.face(f)?.surface.as_ref() else {
            return Ok(None);
        };
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        let dropped =
            surface.drop_point::<NoObject>(k, point, &domain, &DropPointOptions::default())?;
        if !dropped.success {
            return Ok(None);
        }
        // accepted only within `tol`: a distance that is not a number holds nothing
        let distance = surface
            .evaluate_point(k, dropped.result_uv)?
            .distance(point);
        if !(distance.is_finite() && distance <= tol) {
            return Ok(Some(false));
        }
    }
    Ok(Some(true))
}

/// Not the fork's (#16768): whether a round's definition is a rolling ball's of one radius
/// `|off|` (within `tol`): the ball's circle as its section (order 1), no radius law, no
/// chamfer and equal offsets from both supports. Such a round is the envelope of the balls
/// along its spine, every point of it at the ball's radius from the spine across it.
pub fn round_of_one_radius(
    order: u32,
    law: bool,
    chamfer: bool,
    offsets: [f64; 2],
    off: f64,
    tol: f64,
) -> bool {
    let [o0, o1] = offsets;
    order == 1
        && !law
        && !chamfer
        && (o0.abs() - o1.abs()).abs() <= tol
        && (o0.abs() - off.abs()).abs() <= tol
}

/// Not the fork's (#16768): whether the face `surface` at `uv` (on the edge) has an offset by
/// `off` (the ball's signed offset along its normal) that collapses, read from the face's
/// definition, never from a net or from samples:
///
/// - an analytic cylinder, sphere or torus ([`BlendQuadric::from_surface`] reads their own
///   data), or a surface of revolution that is one (a round turned about an axis, as a
///   round along a circular edge is: its rational net is the surface itself, the profile
///   turned exactly, not an approximation of a definition, so the torus the recognisers read
///   off it is the face): its offset is its axis, its centre or its tube's circle
///   ([`QuadricKind::Line`], [`QuadricKind::Point`], [`QuadricKind::Circle`]), its radius
///   (a torus's tube radius) the ball's within `tol` with the ball on its inner side;
/// - a round of one radius ([`round_of_one_radius`]) with the ball on its spine's side
///   (its curvature toward the ball positive): every point of it is that radius from the
///   spine, so its offset by that radius toward the spine is the spine.
///
/// The collapse is of the whole face's offset, so it holds wherever along the edge the
/// ball would touch it. Any other face (a B-spline, or a procedural blend's net, even one
/// recognised as a quadric) is not judged collapsed (`false`).
///
/// # Errors
///
/// Those of the evaluations.
pub fn offset_collapses_by_definition(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    off: f64,
    tol: f64,
) -> Result<bool> {
    match surface.kind() {
        SurfaceKind::Cone(_)
        | SurfaceKind::Sphere(_)
        | SurfaceKind::Torus(_)
        | SurfaceKind::SurfOfRevolution(_) => {
            let face = BlendQuadric::from_surface(k, surface, uv, tol)?;
            Ok(matches!(
                face.offset(off, tol).kind,
                QuadricKind::Line | QuadricKind::Point | QuadricKind::Circle
            ))
        }
        SurfaceKind::ProceduralBlend(pb) => {
            let offsets = [pb.offset(0).unwrap_or(0.0), pb.offset(1).unwrap_or(0.0)];
            if !round_of_one_radius(
                pb.order(),
                pb.law().is_some(),
                pb.chamfer().is_some(),
                offsets,
                off,
                tol,
            ) {
                return Ok(false);
            }
            // the spine on the ball's side: the face curves toward the ball (by 1 / radius)
            Ok(bending_toward_ball(k, surface, uv, off)?.is_some_and(|b| b.k_max > 0.0))
        }
        _ => Ok(false),
    }
}

/// Not the fork's: the radius of the face `surface` at `uv` (on the edge) where the ball, its
/// centre's signed offset along the face's normal `off`, is wider than the face by the face's
/// definition, never from a net or from samples: an analytic cylinder, sphere or torus, or a
/// surface of revolution that is one, with the ball on its inner side and its radius (a torus's
/// tube radius) less than the ball's by more than `tol`
/// ([`BlendQuadric::narrower_than_a_ball`]).
///
/// Such a face curves toward the ball by 1 / its radius across it at every point, so a ball
/// of a larger radius touching it there cuts into it: no ball of that size rolls on the face
/// anywhere along the edge. `None` for any other face: a round's net is not judged so, as the
/// side of it its spine is on is not read from its definition here.
///
/// # Errors
///
/// Those of the evaluations.
pub fn narrower_than_the_ball_by_definition(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    off: f64,
    tol: f64,
) -> Result<Option<f64>> {
    match surface.kind() {
        SurfaceKind::Cone(_)
        | SurfaceKind::Sphere(_)
        | SurfaceKind::Torus(_)
        | SurfaceKind::SurfOfRevolution(_) => {
            Ok(BlendQuadric::from_surface(k, surface, uv, tol)?.narrower_than_a_ball(off, tol))
        }
        _ => Ok(None),
    }
}

/// [`ball_past_an_end`]'s refusal: the edge's end the ball lies past, and the radius at which
/// it first has a section of the round between the edge's ends (an open bound).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PastAnEnd {
    /// The vertex point of the end whose End's plane every ball on the edge's faces lies past.
    pub at: Point3,
    /// The radius below which the ball touching the face on its far tangent edge lies on the
    /// span's side of that plane again: the largest that has a section between the ends.
    pub radius: f64,
}

/// One of a face's two tangent edges at the blended edge's ends: its vertex on the blended
/// edge, its unit direction away from it and its length (a straight edge).
#[derive(Debug, Clone, Copy)]
pub struct TangentLine {
    pub vertex: Point3,
    pub dir: Vec3,
    pub length: f64,
}

/// The centre of the ball touching a face along the straight `line` (its foot on the line,
/// nearest the line's vertex, between its ends within `tol`), the face's normal there moved
/// by the ball being `shift`, that lies on `other` (the other face's offset by the ball): the
/// line moved by `shift` meets the quadric in a quadratic along it. `None` where it does not.
pub fn ball_on_line(line: TangentLine, shift: Vec3, other: &BlendQuadric, tol: f64) -> Option<Point3> {
    let (a, bv, c) = other.implicit();
    let q0 = line.vertex + shift;
    let d = line.dir;
    let mul = |m: &[[f64; 3]; 3], v: Vec3| -> Vec3 {
        let row = |i: usize| m.get(i).copied().unwrap_or([0.0; 3]);
        let [r0, r1, r2] = [row(0), row(1), row(2)];
        Vec3::new(
            r0[0] * v.x + r0[1] * v.y + r0[2] * v.z,
            r1[0] * v.x + r1[1] * v.y + r1[2] * v.z,
            r2[0] * v.x + r2[1] * v.y + r2[2] * v.z,
        )
    };
    let b = Vec3::new(bv[0], bv[1], bv[2]);
    // Q(q0 + t d) = qa t^2 + 2 qb t + qc
    let qa = d.dot(mul(&a, d));
    let qb = q0.dot(mul(&a, d)) + b.dot(d);
    let qc = q0.dot(mul(&a, q0)) + 2.0 * b.dot(q0) + c;
    let mut roots = Vec::new();
    if qa.abs() <= EFF_ZERO * (1.0 + qb.abs()) {
        if qb.abs() > EFF_ZERO {
            roots.push(-qc / (2.0 * qb));
        }
    } else {
        let disc = qb * qb - qa * qc;
        if disc < 0.0 {
            return None;
        }
        let root = disc.sqrt();
        roots.push((-qb - root) / qa);
        roots.push((-qb + root) / qa);
    }
    roots
        .into_iter()
        .filter(|&t| t >= -tol && t <= line.length + tol)
        .min_by(|x, y| x.abs().total_cmp(&y.abs()))
        .map(|t| q0 + d * t)
}

/// A rail of a constant ball's round or chamfer whose ends lie within the part's
/// resolution of each other ([`rail_below_resolution`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RailBelowResolution {
    /// The distance between the rail's ends.
    pub chord: f64,
    /// The resolution: two of the blend's vertex tolerances (its approximation tolerance),
    /// within which the rail's two end vertices would be one.
    pub resolution: f64,
    /// The largest ball radius on this side of the collapse whose rail is longer than the
    /// resolution (an open bound).
    pub fit: f64,
    /// The ball radius at which the rail closes to a point on the axis (the cone's apex
    /// on it: no rail to resolve).
    pub point_size: f64,
    /// The rail lies on the far side of the axis from the edge (its section runs through
    /// the axis): refused whatever its length, `fit` is then `point_size`.
    pub past_axis: bool,
}

/// A coaxial quadric's trace (offset by `off` along its normal) in the meridian
/// half-plane of `axis` through the edge, as a line `(point, unit direction)` in `(r, h)`:
/// `r` the signed distance from the axis along `radial`, `h` along the axis from
/// `axis_point`. A plane square to the axis, a cylinder or its axis, and a cone are lines
/// there; a sphere, a torus or a plane at an angle to the axis have none (`None`). An
/// offset of a cylinder taken through the axis stays on its far side as `r < 0`. Shifting
/// directly in `(r, h)` avoids rounding `q.point + offset` in world coordinates far from
/// the origin.
pub fn meridian_line(
    q: &BlendQuadric,
    off: f64,
    axis_point: Point3,
    axis: Vec3,
    ang_tol: f64,
) -> Option<([f64; 2], [f64; 2])> {
    match q.kind {
        QuadricKind::Plane => {
            if q.dir.cross(axis).length() > ang_tol {
                return None;
            }
            let h = (q.point - axis_point).dot(axis) + q.dir.dot(axis) * off;
            Some(([0.0, h], [1.0, 0.0]))
        }
        QuadricKind::Cylinder => Some(([q.radius + q.side * off, 0.0], [0.0, 1.0])),
        QuadricKind::Line => Some(([off.abs(), 0.0], [0.0, 1.0])),
        QuadricKind::Cone => {
            let s = if q.dir.dot(axis) < 0.0 { -1.0 } else { 1.0 };
            let h = (q.point - axis_point).dot(axis)
                - q.dir.dot(axis) * (q.side * off / det::sin(q.angle));
            Some(([0.0, h], [det::sin(q.angle), s * det::cos(q.angle)]))
        }
        _ => None,
    }
}

/// How far, in units of the unit roundoff times the largest coordinate of a coaxial
/// round's edge, a face's radius may lie from the one it was made with
/// ([`rail_below_resolution`]): a cylinder worked back out of a quarter circle's NURBS form
/// 2.2e5 from the origin came back 1.5e-11 and 5.8e-11 (about `u` times the coordinates)
/// off (#35336); 1024 leaves room for arcs a few times shorter and is still 5e-8 there, and
/// 1.4e-11 60 from the origin: no modelling size.
pub const PLACEMENT_ROUNDING_ULPS: f64 = 1024.0;

/// The foot of `m` on a meridian line (its direction a unit vector).
pub fn foot_on(line: ([f64; 2], [f64; 2]), m: [f64; 2]) -> [f64; 2] {
    let ([px, py], [dx, dy]) = line;
    let s = (m[0] - px) * dx + (m[1] - py) * dy;
    [px + s * dx, py + s * dy]
}

/// Whether the end of `e` at `at` (within `tol`) is a vertex one of `joined` also ends at:
/// the chain runs on there into another blended edge's round.
pub fn end_runs_on(b: &Brep, e: EdgeId, at: Point3, tol: f64, joined: &[EdgeId]) -> Result<bool> {
    use crate::topology::{edge, vertex};
    if joined.is_empty() {
        return Ok(false);
    }
    let (start, end) = edge::start_end_vertices(b, e)?;
    for v in [start, end].into_iter().flatten() {
        if vertex::point(b, v)?.distance(at) > tol {
            continue;
        }
        for other in vertex::edges(b, v, None)? {
            if other != e && joined.contains(&other) {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

pub const OP_CIRCLE_CHORD: &str = "blend::fillet_exact::keep_circle_chord";
