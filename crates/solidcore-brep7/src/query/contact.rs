// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::contact` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::query::contact::*;
pub(crate) use ::solidcore_brep5::query::contact::*;
use crate::methods::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::math::det;
use cad_geom::interval::{round_down, round_up, Interval};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BinaryHeap};

use crate::curve::curve::{Curve, CurveKind};
use crate::error::query::QueryFailure;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{gamma, Verdict};
use crate::geom::extent1d::Extent1d;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::geom::vector2d::Point2;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::mass::integrator::properties::{no_unsure_region, region_material};
use crate::math::{Point3, Vec3};
use crate::query::api_queries::{
    edge_closest_point, face_bounding_box, face_classify_uv, surface_closest_point,
};
use crate::query::brep::{BrepClassifier, BrepQuery};
use crate::query::distance_bound::{plane_distance_lower_bound, BezierPatches, Piece};
use crate::query::planar_disjoint::planar_interiors_disjoint;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::plane::Plane;
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p2::{is_manifold_solid, ArenaNotifyState};
use crate::topology::brep::p3::brep_copy;
use crate::topology::brep::p5::transform_with_notifications;
use crate::topology::face::p2::faceuses;
use crate::topology::{edge, edgeuse::p1 as eu1, loopuse, Brep, EdgeuseId, FaceId, ShellId};
use crate::{EntityRef, Result, SolidError};

/// Classifies every boundary shell of `inner` against `outer`: `Some(true)` if any shell has
/// a point inside `outer`'s material, `Some(false)` only when every distinct shell of `inner`
/// (every lump boundary and every cavity wall) has a point proved more than twice the
/// classification's tolerance from `outer`'s boundary
/// ([`crate::query::distance_bound::face_distance_lower_bound`] over `outer`'s faces) and
/// classified outside `outer`, or `None` when any shell cannot be sampled or decided.
fn point_in(
    k: &Kernel,
    inner: &mut Brep,
    p_inner: &Prepared,
    outer: &Brep,
) -> Result<Option<bool>> {
    use crate::query::distance_bound::face_distance_lower_bound;
    let tol = brep_zone_tol_3d(k, outer, SmallTopoType::NormalSize);
    let clear = 2.0 * tol;
    let mut shells: BTreeMap<(Option<u32>, Option<u32>), Vec<usize>> = BTreeMap::new();
    for (idx, fp) in p_inner.faces.iter().enumerate() {
        let Some(key) = face_shell_key(inner, fp.face)? else {
            return Ok(None);
        };
        shells.entry(key).or_default().push(idx);
    }
    if shells.is_empty() {
        return Ok(None);
    }
    let mut classifier = BrepClassifier::of_brep(outer);
    for face_indices in shells.into_values() {
        let mut shell_outside = false;
        'shell: for idx in face_indices {
            let Some(fp) = p_inner.faces.get(idx) else {
                return Ok(None);
            };
            for piece in &fp.pieces {
                k.check_cancelled(OP)?;
                let (_, uv) = piece.centre();
                let Some(p) = on_face(k, inner, fp, Point2::new(uv[0], uv[1]), true)? else {
                    continue;
                };
                let mut far = true;
                for &g in outer.face_list() {
                    if face_distance_lower_bound(k, outer, g, p, clear)? <= clear {
                        far = false;
                        break;
                    }
                }
                if !far {
                    continue;
                }
                let class = classifier.point_3d_classify(k, p, tol, true);
                match classified_material(classifier.brep(), class)? {
                    Some(false) => {
                        shell_outside = true;
                        break 'shell;
                    }
                    other => return Ok(other),
                }
            }
        }
        if !shell_outside {
            return Ok(None);
        }
    }
    Ok(Some(false))
}

/// Whether `a` and `b` meet at `tol` (module docs), `a` prepared once for several `b`s.
///
/// # Errors
///
/// `InvalidInput` for a tolerance not finite and positive, or a body without faces; those
/// of the pieces, the classifications' cancellation and the closest-point solves' setup.
pub fn meets_prepared(
    k: &Kernel,
    a: &mut Brep,
    pa: &Prepared,
    b: &mut Brep,
    tol: f64,
) -> Result<Contact> {
    if !(tol.is_finite() && tol > 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "the tolerance is finite and positive",
        ));
    }
    let pb = Prepared::new(k, b, pa.origin)?;
    let stop = |lower: f64, upper: f64| upper <= tol || lower > tol;
    let (mut lower, upper, witness, done) =
        bracket(k, a, pa, b, &pb, tol, MAX_CONTACT_PAIRS, &stop)?;
    let verdict = if upper <= tol {
        Verdict::Yes
    } else if !done {
        let clearance = radial_clearance(k, a, pa, b, &pb, tol);
        if let Some(gap) = usable_radial_gap(clearance, upper)? {
            lower = lower.max(gap);
            Verdict::No
        } else {
            Verdict::Undecided
        }
    } else {
        // the boundaries are more than tol apart: they meet only if one encloses the other
        match (point_in(k, b, &pb, a)?, point_in(k, a, pa, b)?) {
            (Some(true), _) | (_, Some(true)) => Verdict::Yes,
            (Some(false), Some(false)) => Verdict::No,
            _ => Verdict::Undecided,
        }
    };
    Ok(Contact {
        verdict,
        lower,
        upper,
        witness,
    })
}

/// [`meets_prepared`] for one pair: `a` prepared about the centre of both bodies' boxes.
///
/// # Errors
///
/// Those of [`meets_prepared`].
pub fn meets(k: &Kernel, a: &mut Brep, b: &mut Brep, tol: f64) -> Result<Contact> {
    let origin = common_origin(k, a, b)?;
    let pa = Prepared::new(k, a, origin)?;
    meets_prepared(k, a, &pa, b, tol)
}

/// Bracket the greatest clearance to the other body's boundary reached by a point of
/// either boundary strictly inside the other body. This depth is zero when their
/// boundaries coincide, even if they share material. A point on a trimmed face
/// proves a lower bound. The upper bound covers its whole surface piece:
/// signed distance is 1-Lipschitz, and the Bézier hull encloses every point of the piece.
///
/// The bracket is refined until it is entirely below the contact tolerance, or above it
/// and at most one eighth of the tolerance wide. Returns the bracket even when the work
/// limit is reached before either of these conclusions.
///
/// # Errors
///
/// `Unsupported` for a surface definition with no exact depth enclosure. Invalid tolerance,
/// an operand that is not a closed manifold solid, cancellation or failure to prepare the faces
/// are reported separately.
pub fn penetration(k: &mut Kernel, a: &Brep, b: &Brep, tol: f64) -> Result<(f64, f64)> {
    const OP: &str = "query::contact::penetration";
    if !(tol.is_finite() && tol > 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "the tolerance is finite and positive",
        ));
    }
    k.check_cancelled(OP)?;
    if !is_manifold_solid(a)? || !is_manifold_solid(b)? {
        return Err(SolidError::invalid_input(
            OP,
            "penetration requires closed manifold solids",
        ));
    }
    for body in [a, b] {
        for &face in body.face_list() {
            k.check_cancelled(OP)?;
            if body.face(face)?.surface.as_ref().is_some_and(|s| {
                matches!(s.kind(), SurfaceKind::BSpline(_)) && s.procedural_definition().is_some()
            }) {
                return Err(SolidError::Unsupported {
                    operation: OP,
                    reason: "the surface definition needs an exact depth enclosure",
                });
            }
        }
    }
    // Move an axis only where both bodies lie within a factor of two of
    // the chosen origin. Subtraction is then exact on that range (Sterbenz).
    let ((al, ah), (bl, bh)) = (body_box(k, a)?, body_box(k, b)?);
    let shift = |lo: f64, hi: f64| {
        if lo > 0.0 && lo >= 0.5 * hi {
            lo
        } else if hi < 0.0 && hi <= 0.5 * lo {
            hi
        } else {
            0.0
        }
    };
    let centre = Point3::new(
        shift(al.x.min(bl.x), ah.x.max(bh.x)),
        shift(al.y.min(bl.y), ah.y.max(bh.y)),
        shift(al.z.min(bl.z), ah.z.max(bh.z)),
    );
    let origin = Point3::new(0.0, 0.0, 0.0);
    let mut placement = Axis2Placement::IDENTITY;
    placement.translate(origin - centre);
    let mut a = brep_copy(k, a)?;
    let mut b = brep_copy(k, b)?;
    // Keep the copies' edit notifications in a context with no caller callbacks.
    let mut context = k.context.metadata_copy();
    for body in [&mut a, &mut b] {
        let mut state = ArenaNotifyState::with_attributes_of(body);
        transform_with_notifications(
            k,
            body,
            &placement,
            None,
            true,
            Some(&mut state.env(Some(&mut context))),
        )?;
        state.restore_attributes(body)?;
    }
    let _exact = NetScope::exact(k);
    if let (Some((ca, ra)), Some((cb, rb))) = (ball(k, &a)?, ball(k, &b)?) {
        let offset = cb - ca;
        let distance = cad_geom::interval::norm3_upper([offset.x, offset.y, offset.z]);
        let depth = (rb - (distance - ra).abs())
            .max(ra - (distance - rb).abs())
            .max(0.0);
        // Both directed depths are 1-Lipschitz in the centre distance.
        let round = [ca.x, ca.y, ca.z, cb.x, cb.y, cb.z, distance, ra, rb]
            .into_iter()
            .map(|x| gamma(32) * x.abs())
            .sum::<f64>();
        if depth.is_finite() && round.is_finite() {
            return Ok((round_down(depth - round).max(0.0), round_up(depth + round)));
        }
    }
    let pa = Prepared::for_depth(k, &a, origin)?;
    let pb = Prepared::for_depth(k, &b, origin)?;
    let mut normals = planar_face_normals(Some(k), &a, &b)?;
    // A placed plane can be stored as an ordinary spline. The coordinate
    // directions still supply certified slabs from its Bézier pieces.
    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        if !normals.iter().any(|n| n.dot(axis).abs() > 1.0 - 1e-6) {
            normals.push(axis);
        }
    }
    let mut ceiling = f64::INFINITY;
    // Both bodies enclose each penetrating point. Along a common normal,
    // the thinner overlap of their supporting slabs limits either directed depth.
    for &normal in &normals {
        k.check_cancelled(OP)?;
        let (Some((a0, a1)), Some((b0, b1))) = (
            depth_extent_along(k, &mut a, &pa, normal)?,
            depth_extent_along(k, &mut b, &pb, normal)?,
        ) else {
            continue;
        };
        let overlap = round_up((a1 - b0).min(b1 - a0)).max(0.0);
        ceiling = ceiling.min(overlap);
        if ceiling <= tol {
            return Ok((0.0, ceiling));
        }
    }
    let (mut cylinders_a, mut cylinders_b) = (Vec::new(), Vec::new());
    if let Some(scale) = box_union_scale(body_box(k, &a)?, body_box(k, &b)?) {
        for cyl in candidate_separating_cylinders(k, &a, &b, scale)? {
            let overlap = round_up(2.0 * cyl.eps);
            if body_inside_cylinder(k, &mut a, &pa, &cyl, None)? {
                if overlap <= tol && body_outside_cylinder(k, &mut b, &pb, &cyl)? {
                    return Ok((0.0, overlap));
                }
                cylinders_a.push(cyl);
            }
            if body_inside_cylinder(k, &mut b, &pb, &cyl, None)? {
                if overlap <= tol && body_outside_cylinder(k, &mut a, &pa, &cyl)? {
                    return Ok((0.0, overlap));
                }
                cylinders_b.push(cyl);
            }
            if let Some(upper) = cylindrical_overlap_bound(k, &mut a, &pa, &mut b, &pb, &cyl, tol)?
            {
                return Ok((0.0, upper));
            }
            if let Some(upper) = cylindrical_overlap_bound(k, &mut b, &pb, &mut a, &pa, &cyl, tol)?
            {
                return Ok((0.0, upper));
            }
        }
    }
    let a_depth = directed_penetration(
        k,
        &mut a,
        &pa,
        &mut b,
        &pb,
        &normals,
        &cylinders_b,
        tol,
        ceiling,
        0.0,
    )?;
    let b_depth = directed_penetration(
        k,
        &mut b,
        &pb,
        &mut a,
        &pa,
        &normals,
        &cylinders_a,
        tol,
        ceiling,
        a_depth.0,
    )?;
    Ok((b_depth.0, a_depth.1.max(b_depth.1)))
}

/// Build the inner enclosure only where every face is proved to occupy a thin
/// strip at the outside of an enclosing slab. An internal wall or void blocks
/// this shortcut unless it too lies entirely outside the proposed core.
pub fn depth_slabs(
    k: &Kernel,
    target: &mut Brep,
    prepared: &Prepared,
    query: &BrepQuery<'_>,
    outer: &[(Vec3, f64, f64)],
    class_tol: f64,
    strip: f64,
) -> Result<Option<Vec<DepthSlab>>> {
    if outer.is_empty()
        || prepared.faces.len() > 16
        || prepared.faces.iter().any(|face| face.pieces.len() != 1)
    {
        return Ok(None);
    }
    let mut slabs = outer
        .iter()
        .map(|&(n, lo, hi)| {
            let direction = n.to_array();
            let norm = direction
                .into_iter()
                .fold(Interval::ZERO, |s, x| s.add(Interval::point(x).square()));
            DepthSlab {
                direction,
                norm: norm.sqrt(),
                outer: [lo, hi],
                inner: [lo, hi],
            }
        })
        .collect::<Vec<_>>();
    for face in &prepared.faces {
        k.check_cancelled("query::contact::penetration")?;
        let mut covered = false;
        for slab in &mut slabs {
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for piece in &face.pieces {
                let (p0, p1) = piece.extent_along(slab.direction)?;
                lo = lo.min(round_down(p0 - face.slack));
                hi = hi.max(round_up(p1 + face.slack));
            }
            if !(lo.is_finite() && hi.is_finite() && lo <= hi) {
                continue;
            }
            if hi <= slab.outer[0] + strip {
                slab.inner[0] = slab.inner[0].max(hi);
                covered = true;
                break;
            }
            if lo >= slab.outer[1] - strip {
                slab.inner[1] = slab.inner[1].min(lo);
                covered = true;
                break;
            }
        }
        if !covered {
            return Ok(None);
        }
    }
    let (a, b) = body_box(k, target)?;
    let point = Point3::new(a.x.midpoint(b.x), a.y.midpoint(b.y), a.z.midpoint(b.z));
    // Depth patches in this query are made about the translated zero origin.
    if slab_point_depth(&slabs, point).0 <= class_tol {
        return Ok(None);
    }
    let class = query.point_3d_classify(k, target, point, class_tol, true)?;
    if let (PointClassType::Region, Some(EntityRef::Region(region))) =
        (class.point_class(), class.object())
    {
        if region_material(target, region)? {
            return Ok(Some(slabs));
        }
    }
    Ok(None)
}

/// Signed distance bracket at a point. Only certified face-distance lower bounds
/// can prove the size of an interior ball. A closest-point candidate on the target
/// supplies an upper bound even if another point on the boundary is nearer.
#[allow(clippy::too_many_arguments)]
pub fn signed_depth_at(
    k: &Kernel,
    target: &mut Brep,
    prepared: &Prepared,
    query: &BrepQuery<'_>,
    point: Point3,
    class_tol: f64,
    want: f64,
    width: f64,
    tol: f64,
    tested: &mut usize,
) -> Result<(f64, f64)> {
    let class = query.point_3d_classify(k, target, point, class_tol, true)?;
    let interior = match (class.point_class(), class.object()) {
        (PointClassType::Region, Some(EntityRef::Region(r))) => Some(region_material(target, r)?),
        (PointClassType::Face | PointClassType::Edge | PointClassType::Vertex, _) => None,
        _ => return Ok((f64::NEG_INFINITY, f64::INFINITY)),
    };
    let mut upper = f64::INFINITY;
    for face in &prepared.faces {
        k.check_cancelled("query::contact::penetration")?;
        if *tested >= MAX_PAIRS {
            break;
        }
        // A trimmed plane cannot supply a closer witness than its support.
        if matches!(face.surface.kind(), SurfaceKind::Plane(plane)
            if plane_distance_lower_bound(plane, point).is_some_and(|lower| lower >= upper))
        {
            continue;
        }
        *tested += 1;
        if let Some((near, _)) = closest_on(k, target, face, point, false)? {
            upper = upper.min(depth_distance_up(point, near));
        }
    }
    let Some(interior) = interior else {
        // A boundary classification leaves the sign open. The exact face
        // point bounds either sign without using the stored topology gap.
        return Ok((-upper, upper));
    };
    let near_depth = (upper - width).max(0.0);
    let target_depth = if interior {
        if upper > tol {
            near_depth.max(round_up(tol))
        } else {
            return Ok((0.0, upper));
        }
    } else {
        want.min(near_depth)
    };
    let mut lower = f64::INFINITY;
    for face in &prepared.faces {
        k.check_cancelled("query::contact::penetration")?;
        if *tested >= MAX_PAIRS {
            lower = 0.0;
            break;
        }
        *tested += 1;
        let want = lower.min(target_depth).min(f64::MAX);
        lower = lower.min(point_trim_lower(k, target, face, point, want, tested)?);
    }
    Ok(if interior {
        (lower.min(upper), upper)
    } else {
        (f64::NEG_INFINITY, -lower)
    })
}

#[allow(clippy::too_many_arguments)]
fn directed_penetration(
    k: &Kernel,
    source: &mut Brep,
    from: &Prepared,
    target: &mut Brep,
    to: &Prepared,
    normals: &[Vec3],
    cylinders: &[CylSpec],
    tol: f64,
    ceiling: f64,
    mut best: f64,
) -> Result<(f64, f64)> {
    // A witness beyond the caller's threshold must lie outside the classification band.
    let class_tol = brep_zone_tol_3d(k, target, SmallTopoType::NormalSize).min(tol * 0.25);
    let query = BrepQuery::of_brep(target);
    let width = tol * 0.125;
    let pruned = |best: f64| if best > tol { best + width } else { tol };
    let mut slabs = Vec::new();
    for &normal in normals {
        k.check_cancelled("query::contact::penetration")?;
        if let Some((lo, hi)) = depth_extent_along(k, target, to, normal)? {
            slabs.push((normal, lo, hi));
        }
    }
    let inner = depth_slabs(k, target, to, &query, &slabs, class_tol, width * 0.25)?;
    let mut heap = BinaryHeap::new();
    for (face, fp) in from.faces.iter().enumerate() {
        let cylinder = cylindrical_depth(fp, cylinders);
        for piece in &fp.pieces {
            k.check_cancelled("query::contact::penetration")?;
            let upper = ceiling.min(cylinder).min(slab_depth(fp, piece, &slabs)?);
            heap.push(DepthPiece {
                face,
                piece: piece.clone(),
                upper,
            });
        }
    }
    let mut tested = 0;
    while let Some(DepthPiece { face, piece, upper }) = heap.pop() {
        k.check_cancelled("query::contact::penetration")?;
        if penetration_decided(best, upper, tol) || tested >= MAX_PAIRS {
            return Ok((best, upper.max(pruned(best))));
        }
        tested += 1;
        let Some(fp) = from.faces.get(face) else {
            return Err(SolidError::invalid_input(OP, "a missing penetration face"));
        };
        let on_trim = piece_on_face(k, source, fp, &piece)?;
        if on_trim == Some(false) {
            continue;
        }
        let (_, [u, v]) = piece.centre();
        let uv = Point2::new(u, v);
        let point = fp.surface.evaluate_point(k, uv)?;
        let (lo, hi) = piece.widened_box()?;
        let p = point - from.origin;
        let radius = cad_geom::interval::norm3_upper([
            (lo[0] - p.x).abs().max((hi[0] - p.x).abs()),
            (lo[1] - p.y).abs().max((hi[1] - p.y).abs()),
            (lo[2] - p.z).abs().max((hi[2] - p.z).abs()),
        ]);
        // Scale each coordinate before summing the rounding allowance. A
        // finite placement far from the origin can overflow an unscaled norm.
        let coord_slack = [p.x, p.y, p.z, from.origin.x, from.origin.y, from.origin.z]
            .into_iter()
            .map(|x| gamma(12) * x.abs())
            .sum::<f64>();
        let reach = radius * (1.0 + gamma(8)) + fp.slack + coord_slack;
        let (lower, centre_upper) =
            if let (Some(inner), SurfaceKind::Plane(plane)) = (&inner, fp.surface.kind()) {
                let (lo, hi) = slab_point_depth(inner, point);
                // Inside the core, its largest inscribed ball gives the lower
                // bound. Elsewhere only the enclosing slabs bound the signed depth.
                let lo = round_down(lo - plane_sample_error(plane, uv, point));
                (if lo > 0.0 { lo } else { f64::NEG_INFINITY }, hi)
            } else {
                signed_depth_at(
                    k,
                    target,
                    to,
                    &query,
                    point,
                    class_tol,
                    radius + tol,
                    width * 0.5,
                    tol,
                    &mut tested,
                )?
            };
        if on_trim == Some(true) {
            best = best.max(lower);
        }
        let upper = upper.min(centre_upper + reach);
        if !penetration_decided(best, upper, tol) {
            for child in piece.quarters()? {
                let upper = upper.min(slab_depth(fp, &child, &slabs)?);
                heap.push(DepthPiece {
                    face,
                    piece: child,
                    upper,
                });
            }
        }
    }
    Ok((best, pruned(best)))
}

/// Certified non-boolean test for whether two closed manifold solids share no interior
/// volume (pure contact or disjoint, never penetrating).
///
/// Runs certified stages in order:
/// 0. Certified body-box separation before building Bézier pieces.
/// 1. Strict separation via [`meets`] at `1e-9`: proves disjointness when boundaries stay
///    apart and every boundary shell of each solid lies outside the other.
/// 2. Certified separating plane from planar face normals and each body's Bézier hulls:
///    proves strictly zero hull overlap along a separating normal.
/// 3. Exact analytic half-space separation along candidate planar faces (handles flush
///    contact with holes, fillets, 180-degree rotations, or tangent cylinders).
/// 4. Exact analytic coaxial-cylinder separation (handles a cylindrical pin seated flush
///    inside a matching cylindrical bore).
/// 5. Exact planar-overlap-region proof when every face meeting the overlap box is a plane
///    with straight edges inside the other body's inflated box (covers multi-face flush
///    contacts such as a tenon in a window on a plate with bolt holes elsewhere).
///
/// Returns [`Verdict::Yes`] only when zero interior overlap (`int(a) ∩ int(b) == ∅`) is
/// certified, [`Verdict::No`] when real interior overlap is proved, and
/// [`Verdict::Undecided`] whenever any ambiguity remains or a work budget is exhausted.
///
/// # Errors
///
/// `InvalidInput` for a body without faces; those of the underlying queries and cancellation
/// checks.
pub fn interiors_disjoint(k: &Kernel, a: &mut Brep, b: &mut Brep) -> Result<Verdict> {
    if !is_manifold_solid(a)?
        || !is_manifold_solid(b)?
        || no_unsure_region(a).is_err()
        || no_unsure_region(b).is_err()
    {
        return Ok(Verdict::Undecided);
    }

    let box_a = body_box(k, a)?;
    let box_b = body_box(k, b)?;
    // Stage 0: fast box-separation check before constructing Bézier hulls or piece heaps.
    if boxes_strictly_apart(k, a, b, box_a, box_b) {
        return Ok(Verdict::Yes);
    }

    let mid = |x: f64, y: f64, z: f64, w: f64| 0.5 * (x.min(z) + y.max(w));
    let origin = Point3::new(
        mid(box_a.0.x, box_a.1.x, box_b.0.x, box_b.1.x),
        mid(box_a.0.y, box_a.1.y, box_b.0.y, box_b.1.y),
        mid(box_a.0.z, box_a.1.z, box_b.0.z, box_b.1.z),
    );
    let pa = Prepared::new(k, a, origin)?;

    // Stage 1: certified strict separation (disjoint boundaries and no containment).
    if meets_prepared(k, a, &pa, b, 1e-9)?.verdict == Verdict::No {
        return Ok(Verdict::Yes);
    }

    // Stage 2a: certified separating plane along any planar face normal of `a` or `b`.
    let pb = Prepared::new(k, b, origin)?;
    if separating_plane_certifies_disjoint(k, a, &pa, b, &pb)? {
        return Ok(Verdict::Yes);
    }

    // Stage 2b: exact analytic half-space separation on candidate planar faces (handles flush
    // face-to-face contact with holes, fillets, 180-degree rotations, or tangent cylinders).
    if let Some(scale) = box_union_scale(box_a, box_b) {
        if analytic_separating_plane_certifies_disjoint(k, a, &pa, b, &pb, scale)? {
            return Ok(Verdict::Yes);
        }

        // Stage 2c: exact analytic coaxial-cylinder separation (handles a cylindrical pin seated
        // flush inside a matching cylindrical bore).
        if analytic_separating_cylinder_certifies_disjoint(k, a, &pa, b, &pb, scale)? {
            return Ok(Verdict::Yes);
        }
    }

    // Stage 3: exact planar-overlap-region interior-disjointness proof.
    planar_interiors_disjoint(k, a, b, box_a, box_b)
}
