// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Operands read at tolerances far apart, made to agree before a boolean where the coarser one
//! allows it (not upstream, tangency-labs/solidcore#3292).
//!
//! A boolean's result takes its operands' larger tolerance: entities the finer operand keeps
//! apart that lie closer than that are one in the result (the two vertices of a short edge
//! merge, its faces' edges run together), and the check refuses the body (`SmFace` test #34,
//! partially coincident edges). A part read from a file at the file's round tolerance
//! (0.01 mm) joined by one with edges of a few microns, such as a letter read finer for its
//! own short edges (`solidcore-step`'s feature tolerance), is the case.
//!
//! The same holds at one vertex: a vertex with a tolerance larger than its body's (an imported
//! corner whose tolerance covers its gap) may hold a whole edge of the other operand, which is
//! then one point in the result, and is squeezed before the boolean (`squeezed_into_balls`).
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
use crate::topology::brep::validation::spatial::SpatialIndex;
use crate::topology::brep::validation::update_tolerances_after_boolean;
use crate::topology::brep::validation::CheckLevel;
use crate::topology::face::p3::set_tolerance as face_set_tolerance;
use crate::topology::{edge, vertex, Brep, EdgeId};

/// Two different drops of a corner on the two straight edges of a planar corner are
/// two places. If both lie in the intersection search bands but past the edges' own
/// coincidence reach, imprinting the corner on either edge can also join it to the
/// other drop. Resolve their separation before any face pair is classified.
pub fn distinct_corner_feet(k: &Kernel, body: &Brep, other: &Balls, zone: f64) -> Result<f64> {
    let mut smallest = f64::INFINITY;
    // A longer separation already fits the operands' feature resolution.
    let window = zone / FEATURE_MARGIN;
    let index = SpatialIndex::new(
        other
            .by_x
            .iter()
            .map(|(p, _)| Some(Extent3d::from_point(*p))),
    );
    for id in body.vertices().ids() {
        let v = body.vertex(id)?;
        k.check_cancelled("boolean::operand_tolerances::distinct_corner_feet")?;
        for candidate in index.near_point(v.point, window) {
            let Some(&(q, q_zone)) = other.by_x.get(candidate) else {
                continue;
            };
            let apart = distance(v.point, q);
            let separation = apart.value - apart.bound;
            // These are two different native corners even at the intersection search width.
            if !(separation > v.tolerance + q_zone && separation <= window) {
                continue;
            }
            for f in vertex::faces(body, id)? {
                let Some(SurfaceKind::Plane(plane)) =
                    body.face(f)?.surface.as_ref().map(Surface::kind)
                else {
                    continue;
                };
                let position = plane.position();
                let normal = position.z_axis();
                let len = normal.length();
                if !(len.is_finite() && len > 0.0) {
                    continue;
                }
                // A stored vertex can sit off its own face within its tolerance.
                // Both corners must lie on the actual plane to coordinate rounding.
                if ![v.point, q].into_iter().all(|p| {
                    let delta = p - position.origin();
                    let round = gamma(12) * delta.length() + UNDERFLOW_ROOT;
                    delta.dot(normal).abs() <= round * len
                }) {
                    continue;
                }
                let mut feet: Vec<(Point3, f64, f64, f64)> = Vec::new();
                for e in vertex::edges(body, id, Some(f))? {
                    let ed = body.edge(e)?;
                    let Some(CurveKind::Line(support)) = ed.curve.as_ref().map(Curve::kind) else {
                        continue;
                    };
                    // Evaluate both ends about q, retaining the line's native parameterisation.
                    // Subtraction rounds relative to the local offset; constructing a world
                    // foot and then subtracting q would introduce a second, world-sized rounding.
                    let origin = support.line_point() - q;
                    let direction = support.line_vector();
                    let scale = support.line_scale();
                    let endpoint = |t| {
                        let (step, size) = if let Some(step) = support.exact_step_parameter_at(t) {
                            (step, step.abs())
                        } else {
                            let step = support.convert_t_from_nurbs_to_step(t);
                            // The interpolated parameter is lo + offset. |lo| + |offset|
                            // is bounded by 2 |lo| + |step| even if those terms cancel.
                            (step, 2.0 * support.step_interval().min().abs() + step.abs())
                        };
                        (origin + (step * scale) * direction, size)
                    };
                    let (start, start_size) = endpoint(ed.interval.min());
                    let (end, end_size) = endpoint(ed.interval.max());
                    let line = end - start;
                    let len = line.length();
                    let coordinate_error = gamma(32)
                        * (origin.length()
                            + scale.abs() * direction.length() * (start_size + end_size))
                        + UNDERFLOW_ROOT;
                    if len.partial_cmp(&coordinate_error) != Some(core::cmp::Ordering::Greater) {
                        continue;
                    }
                    let from_start = -start;
                    let fraction = from_start.dot(line) / line.dot(line);
                    let rounding =
                        coordinate_error * (1.0 + from_start.length() / (len - coordinate_error));
                    if !(fraction * len > rounding && (1.0 - fraction) * len > rounding) {
                        continue;
                    }
                    let foot = start + fraction * line;
                    let gap = foot.length();
                    let contact = coincidence_tol_3d(k, q_zone, ed.tolerance);
                    // The foot is distinctly off this edge, but the wider intersection
                    // search still includes it (including rounding at the band's end).
                    if !(gap - rounding > contact && gap - rounding <= q_zone + ed.tolerance) {
                        continue;
                    }
                    for &(other_foot, other_zone, other_gap, other_error) in &feet {
                        let span = foot.distance(other_foot) - rounding - other_error;
                        if span > coincidence_tol_3d(k, ed.tolerance, other_zone) {
                            smallest = smallest.min(span).min(gap - rounding).min(other_gap);
                        }
                    }
                    feet.push((foot, ed.tolerance, gap - rounding, rounding));
                }
            }
        }
    }
    Ok(smallest)
}

/// Distinct parallel analytic supports introduce a feature even when neither
/// operand has a short edge (a plane just inside a block is the simplest case).
/// Use a lower bound on their separation, excluding supports already coincident
/// at their declared tolerances. Resolving rounding alone would turn tolerated
/// offsets at a curved seam into artificial sliver features.
pub fn distinct_parallel_planes(k: &Kernel, a: &Brep, b: &Brep) -> Result<f64> {
    let mut smallest = f64::INFINITY;
    for fa in a.faces().ids() {
        k.check_cancelled("boolean::operand_tolerances::distinct_parallel_planes")?;
        let Some(SurfaceKind::Plane(pa)) = a.face(fa)?.surface.as_ref().map(Surface::kind) else {
            continue;
        };
        let ap = pa.position();
        let n = ap.z_axis();
        let len = n.length();
        if !(len.is_finite() && len > 0.0) {
            continue;
        }
        for fb in b.faces().ids() {
            let Some(SurfaceKind::Plane(pb)) = b.face(fb)?.surface.as_ref().map(Surface::kind)
            else {
                continue;
            };
            let bp = pb.position();
            // Only exactly parallel stored normals: near-parallel planes can
            // intersect, so their origin offset is not a separation bound.
            if n.cross(bp.z_axis()).length() != 0.0 {
                continue;
            }
            let delta = bp.origin() - ap.origin();
            let gap = delta.dot(n).abs() / len;
            // Three subtractions, three products, two additions and division;
            // gamma(12) also covers normal length and the final subtraction.
            let round = gamma(12) * (ap.origin().length() + bp.origin().length()) + UNDERFLOW_ROOT;
            let separation = gap - round;
            // An offset inside either face's declared coincidence reach is
            // already one place, not a feature to resolve more finely. In
            // particular, tightening to a fraction of such an offset would
            // invalidate the absorbed vertex balls used at curved seams.
            let size = ap.origin().length().max(bp.origin().length());
            let coincidence =
                coincidence_reach_3d(k, a.face(fa)?.tolerance, b.face(fb)?.tolerance, size);
            if separation > coincidence {
                smallest = smallest.min(separation);
            }
        }
    }
    Ok(smallest)
}

type CircularRims = BTreeMap<[u64; 3], Vec<(RadialSupport, Point3, f64)>>;
pub const OP_DISTINCT_RIMS: &str = "boolean::operand_tolerances::distinct_circular_rims";

/// A cap on a cylindrical wall. The wall continues at the rim's radius. On a sphere or
/// another varying-radius support, a radial gap at the cap can close immediately beside it.
fn is_cylindrical_cap_rim(body: &Brep, id: EdgeId, axis: Point3) -> Result<bool> {
    let faces = edge::faces(body, id, None)?;
    let [first, second] = faces.as_slice() else {
        return Ok(false);
    };
    let kind = |face| -> Result<_> { Ok(body.face(face)?.surface.as_ref().map(Surface::kind)) };
    let ((Some(SurfaceKind::Plane(_)), Some(SurfaceKind::Cone(cylinder)))
    | (Some(SurfaceKind::Cone(cylinder)), Some(SurfaceKind::Plane(_)))) =
        (kind(*first)?, kind(*second)?)
    else {
        return Ok(false);
    };
    // The closed circle already supplies the rim plane. A fitted cap plane need not
    // reproduce its normal bit for bit. The finer-zone check validates both face trims.
    let wall_axis = cylinder.rev().position().z_axis();
    Ok(cylinder.is_cylinder_class() && (wall_axis == axis || wall_axis == -axis))
}

/// Closed circular ends of cylindrical walls grouped by their exact centre.
fn circular_rims(k: &Kernel, body: &Brep) -> Result<CircularRims> {
    let mut rims = CircularRims::new();
    for id in body.edges().ids() {
        k.check_cancelled(OP_DISTINCT_RIMS)?;
        let edge = body.edge(id)?;
        let Some(curve) = edge.curve.as_ref() else {
            continue;
        };
        let CurveKind::Ellipse(circle) = curve.kind() else {
            continue;
        };
        let radius = circle.radius();
        if !(circle.is_circle_class() && circle.radius_y == radius && radius > 0.0) {
            continue;
        }
        let (start, end) = edge::start_end_vertices(body, id)?;
        if start.is_none() || start != end {
            continue;
        }
        let axis = circle.position.z_axis();
        if !is_cylindrical_cap_rim(body, id, axis)? {
            continue;
        }
        let Some(radial) = RadialSupport::curve(curve) else {
            continue;
        };
        let center = circle.position.origin();
        let coords = [center.x, center.y, center.z];
        if !coords.into_iter().all(f64::is_finite) {
            continue;
        }
        let key = coords.map(|x| (x + 0.0).to_bits());
        rims.entry(key)
            .or_default()
            .push((radial, axis, edge.tolerance));
    }
    Ok(rims)
}

/// Two concentric rims in one plane are separated everywhere by their radius difference.
/// Where that gap fits inside the imprint's search band, the imprint can put the outer rim on
/// the inner rim's disc and discard the material between them. Lower the working zone only
/// for a positive gap proved after rounding, keeping exact coincidences as contacts.
///
/// A gap within the rounding of the rims' coordinates is a contact too: two evaluations of one
/// point of a rim can differ by [`GAP_REMEASURE_ULPS`] units in the last place of its largest
/// coordinate, so a narrower gap does not tell two places apart, and the operands need not be
/// provable at a zone finer than it. For a pin of radius 2.5 filling a hole 1.07e-12 wider, 3 m
/// from the origin, the attempt halved the trims until its budget was spent, and the operands
/// then kept their zones all the same (#36208).
pub fn distinct_circular_rims(k: &Kernel, a: &Brep, b: &Brep) -> Result<f64> {
    let mut smallest = f64::INFINITY;
    let b_rims = circular_rims(k, b)?;
    if b_rims.is_empty() {
        return Ok(smallest);
    }
    for (center, rims) in circular_rims(k, a)? {
        k.check_cancelled(OP_DISTINCT_RIMS)?;
        let Some(other_rims) = b_rims.get(&center) else {
            continue;
        };
        let far = center
            .into_iter()
            .fold(0.0f64, |far, x| far.max(f64::from_bits(x).abs()));
        for (rim, normal, tol) in rims {
            for &(other, other_normal, other_tol) in other_rims {
                k.check_cancelled(OP_DISTINCT_RIMS)?;
                if normal != other_normal && normal != -other_normal {
                    continue;
                }
                let Some((separation, size)) = rim.concentric_separation(other) else {
                    continue;
                };
                // The imprint can find an end vertex within the sum of its tolerance and
                // the source zone, even when the rims themselves are already distinct.
                let reach = coincidence_reach_3d(k, tol, other_tol, size)
                    .max(zone_reach_3d(tol + other_tol, size));
                let largest = far + size;
                let one_place = GAP_REMEASURE_ULPS * (next_up(largest) - largest);
                if separation > one_place && separation <= reach {
                    smallest = smallest.min(separation);
                }
            }
        }
    }
    Ok(smallest)
}

/// The share of a body's shortest edge its tolerance may reach: solidcore-step reads a part
/// at this share of its shortest edge where the file's stated tolerance cannot tell its
/// features apart (`FEATURE_MARGIN` there), and the same holds for a boolean's result.
pub const FEATURE_MARGIN: f64 = 0.25;

/// The shortest distance between the two vertices of an edge of `b` (a closed edge aside);
/// infinite for a body with none.
pub fn shortest_edge(b: &Brep) -> Result<f64> {
    let mut shortest = f64::INFINITY;
    for e in b.edges().ids().collect::<Vec<_>>() {
        let (Some(p), Some(q)) = (edge::start_vertex(b, e)?, edge::end_vertex(b, e)?) else {
            continue;
        };
        if p == q {
            continue;
        }
        let d = b.vertex(p)?.point.distance(b.vertex(q)?.point);
        if d > 0.0 && d < shortest {
            shortest = d;
        }
    }
    Ok(shortest)
}

/// Whether one of `a` and `b` carries a valid sub-default zone tolerance strictly finer than the
/// other's, so a boolean refused with [`crate::error::boolean::BooleanFailure::FaceLoopsTouch`]
/// may be retried after tightening the coarser operand to that finer tolerance
/// ([`tighten_coarse_to_sub_default_finer`]).
pub fn has_sub_default_finer(a: &Brep, b: &Brep) -> bool {
    let (ta, tb) = (a.tolerance(), b.tolerance());
    let (fine, coarse) = match ta.partial_cmp(&tb) {
        Some(core::cmp::Ordering::Less) => (ta, tb),
        Some(core::cmp::Ordering::Greater) => (tb, ta),
        _ => return false,
    };
    fine.is_finite()
        && fine > 0.0
        && fine != UNINIT_TOL
        && fine != USE_DEFAULT
        && fine < ZONE_TOL_3D
        && fine < coarse
}

/// The vertex balls of an operand, each a vertex's point and tolerance, in the order of their
/// points' x (ties in the vertices' order), with the widest tolerance: an edge's ends are
/// looked for only among the balls whose x lies within that of an end.
pub struct Balls {
    pub by_x: Vec<(Point3, f64)>,
    pub widest: f64,
}

impl Balls {
    /// The balls of every vertex of `b`.
    ///
    /// # Errors
    /// Those of the vertex walk.
    pub fn of(b: &Brep) -> Result<Self> {
        let mut by_x = Vec::new();
        for v in b.vertices().ids().collect::<Vec<_>>() {
            let x = b.vertex(v)?;
            by_x.push((x.point, x.tolerance));
        }
        // (a stable sort, so equal x keep the vertices' order; NaN last)
        by_x.sort_by(|a, b| a.0.x.total_cmp(&b.0.x));
        let widest = by_x.iter().fold(0.0f64, |w, &(_, tol)| w.max(tol));
        Ok(Self { by_x, widest })
    }

    /// The balls whose point's x lies within twice the widest tolerance of `x`: every ball
    /// that can hold a point at `x`, the window's own rounding far inside the doubling.
    pub fn near(&self, x: f64) -> &[(Point3, f64)] {
        let reach = 2.0 * self.widest;
        let lo = self.by_x.partition_point(|b| b.0.x < x - reach);
        let hi = self.by_x.partition_point(|b| b.0.x <= x + reach);
        self.by_x.get(lo..hi).unwrap_or_default()
    }
}

/// Whether `p` lies within `tol` of `at`, the distance enclosed: its computed value plus the
/// bound on its rounding (three differences, their squares, two sums and a square root).
pub fn within(p: Point3, at: Point3, tol: f64) -> bool {
    p.distance(at) + gamma(8) * (p.length() + at.length()) <= tol
}

/// The first edge of `b` (an open one, between two vertices) whose two vertices and whose curve
/// over its interval all lie within the tolerance of one of `balls`; `None` when there is
/// none. The curve is held by its certified box (`Curve::certified_bounding_box`), whose
/// farthest point from the ball's centre is one of its corners; an edge whose curve has no
/// certified box (a curve on a surface, a tangent-field curve) is not proved to lie in a ball.
/// Every distance is enclosed ([`within`]).
///
/// # Errors
/// Those of the entity walks; a cancellation or an unported step in a curve's box.
pub fn edge_in_a_ball(k: &Kernel, b: &Brep, balls: &Balls) -> Result<Option<EdgeId>> {
    for e in b.edges().ids().collect::<Vec<_>>() {
        let (Some(s), Some(t)) = (edge::start_vertex(b, e)?, edge::end_vertex(b, e)?) else {
            continue;
        };
        if s == t {
            continue;
        }
        let (p, q) = (b.vertex(s)?.point, b.vertex(t)?.point);
        // (no ball holds two points farther apart than its diameter, nor a NaN distance)
        let short = p.distance(q) <= 2.0 * balls.widest;
        if !short {
            continue;
        }
        let ends_held = |at: Point3, tol: f64| within(p, at, tol) && within(q, at, tol);
        if !balls.near(p.x).iter().any(|&(at, tol)| ends_held(at, tol)) {
            continue;
        }
        let Some(curve) = edge::curve(b, e)? else {
            continue;
        };
        let interval = edge::interval(b, e)?;
        let curve_box = match curve.certified_bounding_box(k, &interval) {
            Ok(c) => c,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            // (an edge whose curve has no certified box is not proved to lie in a ball)
            Err(_) => None,
        };
        let Some(curve_box) = curve_box else {
            continue;
        };
        let held = balls.near(p.x).iter().any(|&(at, tol)| {
            ends_held(at, tol) && curve_box.corners().into_iter().all(|c| within(c, at, tol))
        });
        if held {
            return Ok(Some(e));
        }
    }
    Ok(None)
}

/// The smallest model size (the diagonal of the operands' joint box) the kernel's default
/// zone tolerance is meant for: SMLib's size bands (`SmTol::SizeEstimateToZoneTol3d`,
/// [`size_estimate_to_zone_tol_3d`]) give 1e-5 from 0.5 to 500, a tenth of that from 0.005
/// to 0.5 and a hundredth from 0.00005 to 0.005.
pub const NORMAL_SIZE: f64 = 0.5;

/// The diagonal of the joint box of `a` and `b` when every vertex of both lies within
/// [`NORMAL_SIZE`] of the others (the box is only computed then: a part of normal size is
/// told by its vertices alone); `None` for a part of normal size or larger.
pub fn small_joint_size(k: &Kernel, a: &Brep, b: &Brep) -> Result<Option<f64>> {
    let mut corners = Extent3d::new();
    for body in [a, b] {
        for v in body.vertices().ids().collect::<Vec<_>>() {
            corners = corners.union(&Extent3d::from_point(body.vertex(v)?.point));
        }
    }
    if !corners.is_init() && corners.size().length() >= NORMAL_SIZE {
        return Ok(None);
    }
    let opts = BoundingBoxOptions {
        expand_by_zone_tol_3d: false,
        ..BoundingBoxOptions::default()
    };
    let joint = calculate_bounding_box(k, a, opts)?.union(&calculate_bounding_box(k, b, opts)?);
    // (`is_init` answers whether the box is still the empty one it starts as)
    if joint.is_init() {
        return Ok(None);
    }
    let size = joint.size().length();
    Ok((size.is_finite() && size > 0.0 && size < NORMAL_SIZE).then_some(size))
}

/// `b` with its tolerance and every face's, edge's and vertex's larger than `zone` set to
/// `zone` (a kernel zone tolerance), smaller ones as they are, and then every edge and vertex
/// grown to cover its own gaps.
///
/// # Errors
/// Those of the entity walks and the tolerance update.
pub fn tightened(k: &mut Kernel, b: &mut Brep, zone: f64) -> Result<()> {
    for f in b.faces().ids().collect::<Vec<_>>() {
        if b.face(f)?.tolerance > zone {
            face_set_tolerance(b, f, zone, false, false)?;
        }
    }
    for e in b.edges().ids().collect::<Vec<_>>() {
        if b.edge(e)?.tolerance > zone {
            edge::set_tolerance(b, e, zone, false, false)?;
        }
    }
    for v in b.vertices().ids().collect::<Vec<_>>() {
        if b.vertex(v)?.tolerance > zone {
            vertex::set_tolerance(b, v, zone, false, false)?;
        }
    }
    if b.tolerance() > zone {
        b.set_tolerance(zone);
    }
    // what the body's own gaps need, edge by edge and vertex by vertex
    update_tolerances_after_boolean(k, b)?;
    Ok(())
}
