// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::two_offsets` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::FilletBody;
use super::FilletObject;
use super::FilletSurfaceGenerator;
use crate::blend::blend_refusal::{chains_among, setback_below_resolution, BlendRefusal};
use crate::blend::chamfer_section;
use crate::blend::chamfer_side::{
    narrowest_wedge_station, widest_wedge_bound, widest_wedge_station,
};
use crate::blend::fillet_geom::p1::{FilStatus, FilletErrorType};
use crate::blend::fillet_solver::p5::is_knife_edge;
use crate::geom::tol::zone_tol3d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::math::det;
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::implicit::{AnalyticSupport, Implicit};
use crate::surface::procedural_blend::chamfer::{ChamferDefinition, ChamferSize};
use crate::surface::surface::SurfaceKind;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{evaluate_binormal, BinormalOptions};
use crate::topology::{edge, EdgeId, EdgeuseId};
use crate::{EntityRef, Kernel, Result, SolidError};

/// The operation path of [`FilletSession::prepare_per_edge_two_offsets`]'s errors.
pub const OP: &str = "blend::fillet_executive::session::prepare_per_edge_two_offsets";

/// The operation path of [`FilletSession::prepare_chamfers_along`]'s errors (and so of
/// [`FilletSession::prepare_chamfers`]'s).
pub const OP_ALONG: &str = "blend::fillet_executive::session::prepare_chamfers_along";

/// A reviewed defect of the preparation at `op`: a list entry, edge use or definition it
/// checked or built itself before reading it, `why` saying why it is there. Status `SM_ERR_INVALID_INPUT`, as
/// the phrase cause it replaces had.
pub fn defect(op: &'static str, why: &'static str) -> SolidError {
    crate::error::Failure::new(op, crate::error::blend::BlendFailure::Defect { why })
        .with_status(crate::error::SM_ERR_INVALID_INPUT)
        .into_error()
}

/// The caller's chamfer size for edge `id` is not one it can take.
pub fn size_invalid(id: EdgeId) -> SolidError {
    SolidError::blend_at(
        OP_ALONG,
        crate::error::blend::BlendFailure::ChamferSizeInvalid,
        EntityRef::Edge(id),
    )
}

/// The caller's lists for `edges` edges: none empty where a value is needed (`lengths`
/// each with whether it may be empty), else one value or one per edge.
pub fn check_lists(op: &'static str, edges: usize, lengths: &[(usize, bool)]) -> Result<()> {
    if edges == 0 {
        return Err(SolidError::blend(
            op,
            crate::error::blend::BlendFailure::NoEdgesGiven,
        ));
    }
    for &(given, may_be_empty) in lengths {
        if !(given == edges || given == 1 || (may_be_empty && given == 0)) {
            return Err(SolidError::blend(
                op,
                crate::error::blend::BlendFailure::PerEdgeListLength { edges, given },
            ));
        }
    }
    Ok(())
}

/// Why a list entry is there: the caller's lists are checked one value or one per edge
/// ([`check_lists`]) before any is read, and the run-on edges added take one each.
const LISTS_CHECKED: &str = "the lists are checked one value or one per edge before any entry is read, and each run-on edge added takes one";

/// Why an edge's per-edge entry is there: the preparation pushes one per edge in order.
pub const ONE_PER_EDGE: &str =
    "the preparation pushes one wedge, measure and chain entry per edge, in the edges' order";

/// Why an edge's radial edge use is there: [`FilletSession::blendable_edgeuse`] has just
/// returned its blend edge use, which it refuses for an edge without two faces (a lamina).
pub const RADIAL_OF_BLENDABLE: &str =
    "the edge's blend edge use was just found, which needs the edge to lie between two faces";

/// The support a chamfer's first size is along: one of its edge's two faces, as the
/// caller named it, or support 1 or 2 of the edge's blend edge use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Along {
    Support { second: bool },
    Face(crate::topology::FaceId),
}

/// The tangency of a solver these prepare, radians: 10 degrees.
pub const TANGENCY: f64 = 10.0 * (crate::math::PI / 180.0);

/// How many of a chain's edge tolerances the smallest setback keeps at its widest station: a
/// bound that is open, as a refusal's fit size is (`docs/generic-blend.md`, §3.5).
pub const FOLD_MARGIN: f64 = 1000.0;

pub fn value<T: Copy>(op: &'static str, values: &[T], index: usize) -> Result<T> {
    values
        .get(if values.len() == 1 { 0 } else { index })
        .copied()
        .ok_or_else(|| defect(op, LISTS_CHECKED))
}

/// The refusal of `size` on edge `id` at `wedge`, which [`ChamferDefinition::new`] refused:
/// [`BlendRefusal::ChamferAngleTooLarge`] for a good angle past a good wedge's room, else
/// native invalid input.
pub fn refused_size(id: EdgeId, size: ChamferSize, wedge: f64) -> SolidError {
    match size {
        ChamferSize::DistanceAngle { angle, .. }
            if wedge > 0.0
                && wedge < crate::math::PI
                && angle > 0.0
                && angle.is_finite()
                && angle + wedge >= crate::math::PI =>
        {
            BlendRefusal::ChamferAngleTooLarge {
                edge: id,
                angle,
                largest: crate::math::PI - wedge,
            }
            .error(OP_ALONG, crate::error::SM_ERR_INVALID_INPUT)
        }
        _ => size_invalid(id),
    }
}

/// One edge's chamfer for [`FilletSession::prepare_chamfers_along`]: on straight sections, and
/// where its faces bend in an exact section ([`exact_section`]) on their curves, with those
/// offsets in the order first size, second ([`crate::blend::chamfer_section`]); and whether it
/// is solved at every station.
#[derive(Clone, Copy)]
pub struct Prepared {
    pub straight: ChamferDefinition,
    pub curved: Option<(ChamferDefinition, [f64; 2])>,
    pub stationwise: bool,
}

/// How far each face of edges uses `u0`, `u1` bends towards the other face in the section square
/// to the edge at parameter `t` (1/length, [`crate::blend::chamfer_section`]): its normal
/// curvature along the direction into the face, signed towards the other face. `None` where a
/// face has no curvature there (a pole), which leaves the section straight.
pub fn section_bends(
    k: &Kernel,
    b: &mut crate::Brep,
    u0: EdgeuseId,
    u1: EdgeuseId,
    t: f64,
) -> Result<Option<[f64; 2]>> {
    let o = BinormalOptions::default();
    let e0 = evaluate_binormal(k, b, u0, t, false, &o)?;
    let e1 = evaluate_binormal(k, b, u1, t, false, &o)?;
    let mut bends = [0.0; 2];
    for (slot, (e, other, u)) in bends.iter_mut().zip([(&e0, &e1, u0), (&e1, &e0, u1)]) {
        let face = eu1::face(b, u)?.ok_or_else(|| {
            SolidError::invalid_input(
                "blend::fillet_executive::session::section_bends",
                "an edge use bounds no face",
            )
        })?;
        let Some(p) = crate::query::continuity::principal_curvatures(k, b, face, e.point)? else {
            return Ok(None);
        };
        let along = e.binormal.unitize()?;
        // towards the other face: the part of its direction square to this one
        let toward = (other.binormal - along * other.binormal.dot(along)).unitize()?;
        let (c1, c2) = (along.dot(p.d1), along.dot(p.d2));
        // a sphere bends alike every way, by its mean curvature: its two principal ones are apart
        // by the root of a difference that is nothing but rounding, 1e-8 of them, other at each
        // edge of a rim, which the offsets magnify past what its edges may differ by
        let convex = match symmetry(b, u)? {
            Some(Symmetry::Sphere { .. }) => p.mean,
            _ => p.k1 * c1 * c1 + p.k2 * c2 * c2,
        };
        *slot = -convex * p.normal.dot(toward);
    }
    Ok(Some(bends))
}

/// How far each face of the knife edge with edge uses `u0`, `u1` bends towards the other in the
/// section square to the edge at parameter `t`, as [`section_bends`] for an edge with a wedge.
/// At a knife edge the faces leave the edge along one direction and share a normal line, so
/// the other face lies along that line, on the side the faces part to: the side the other face
/// bends to more. `None` where a face has no curvature there (a pole), or the faces bend alike
/// there (they do not part to second order). With them, each face's unit direction towards the
/// other, along that line.
pub fn knife_bends(
    k: &Kernel,
    b: &mut crate::Brep,
    u0: EdgeuseId,
    u1: EdgeuseId,
    t: f64,
) -> Result<Option<([f64; 2], [Vec3; 2])>> {
    let o = BinormalOptions::default();
    let mut normal = None;
    // each face's curvature in the section towards the first face's normal
    let mut towards = [0.0; 2];
    for (slot, u) in towards.iter_mut().zip([u0, u1]) {
        let e = evaluate_binormal(k, b, u, t, false, &o)?;
        let face = eu1::face(b, u)?.ok_or_else(|| {
            SolidError::invalid_input(
                "blend::fillet_executive::session::knife_bends",
                "an edge use bounds no face",
            )
        })?;
        let Some(p) = crate::query::continuity::principal_curvatures(k, b, face, e.point)? else {
            return Ok(None);
        };
        let n = *normal.get_or_insert(p.normal);
        let along = e.binormal.unitize()?;
        let (c1, c2) = (along.dot(p.d1), along.dot(p.d2));
        let convex = match symmetry(b, u)? {
            Some(Symmetry::Sphere { .. }) => p.mean,
            _ => p.k1 * c1 * c1 + p.k2 * c2 * c2,
        };
        *slot = -convex * p.normal.dot(n);
    }
    let [k0, k1] = towards;
    // the second face rises off the first by (k1 - k0) s^2 / 2 along `n`: the side it lies on
    let parting = k1 - k0;
    if !(parting.is_finite() && parting.abs() > chamfer_section::STRAIGHT) {
        return Ok(None);
    }
    let side = parting.signum();
    let Some(n) = normal else {
        return Ok(None);
    };
    let n = n.unitize()?;
    Ok(Some(([side * k0, -side * k1], [n * side, n * -side])))
}

/// The face of edge use `own` where it holds the point the arc length `along` from the edge on
/// the circle it bends in by `bend` ([`section_bends`]), in the section square to the edge at
/// parameter `t`: `None` where the face ends before that point. `other` is the edge use of the
/// other face.
pub fn face_reaches(
    k: &Kernel,
    b: &mut crate::Brep,
    [own, other]: [EdgeuseId; 2],
    t: f64,
    bend: f64,
    along: f64,
) -> Result<Option<crate::topology::FaceId>> {
    let o = BinormalOptions::default();
    let into = evaluate_binormal(k, b, own, t, false, &o)?
        .binormal
        .unitize()?;
    let across = evaluate_binormal(k, b, other, t, false, &o)?.binormal;
    let toward = (across - into * across.dot(into)).unitize()?;
    face_holds(k, b, own, t, toward, bend, along)
}

/// [`face_reaches`] with the unit direction `toward` the other face given: at a knife edge the
/// faces leave the edge along one direction, and it is along their normal ([`knife_bends`]).
pub fn face_holds(
    k: &Kernel,
    b: &mut crate::Brep,
    own: EdgeuseId,
    t: f64,
    toward: Vec3,
    bend: f64,
    along: f64,
) -> Result<Option<crate::topology::FaceId>> {
    let Some(face) = eu1::face(b, own)? else {
        return Ok(None);
    };
    let e = evaluate_binormal(k, b, own, t, false, &BinormalOptions::default())?;
    let into = e.binormal.unitize()?;
    let [x, y] = chamfer_section::point_along(bend, along);
    let point = e.point + into * x + toward * y;
    let zone = zone_tol3d(k, b.face(face)?.tolerance);
    let mut class = PointClassification::new(zone);
    point_3d_classify(
        k,
        b,
        face,
        point,
        zone,
        true,
        &mut class,
        Point3dClassifyOptions::default(),
    )?;
    Ok(matches!(
        class.point_class(),
        PointClassType::Face | PointClassType::Edge | PointClassType::Vertex
    )
    .then_some(face))
}

/// Whether the section across edge `id`, between the faces of its edge uses `u0`, `u1`, is
/// exactly a circle or a line on each face and the same all along it ([`exact_section`], from
/// the faces' kinds, at the edge's middle over its span).
pub fn section_is_exact(
    k: &Kernel,
    target: &mut crate::Brep,
    id: EdgeId,
    u0: EdgeuseId,
    u1: EdgeuseId,
) -> Result<bool> {
    let (Some(a), Some(b)) = (symmetry(target, u0)?, symmetry(target, u1)?) else {
        return Ok(false);
    };
    let interval = target.edge(id)?.interval;
    let tol = target.tolerance();
    let o = BinormalOptions::default();
    let mut point =
        |t: f64| -> Result<Point3> { Ok(evaluate_binormal(k, target, u0, t, false, &o)?.point) };
    let (start, at, end) = (
        point(interval.evaluate(0.0))?,
        point(interval.evaluate(0.5))?,
        point(interval.evaluate(1.0))?,
    );
    // the edge's span: a closed edge's ends meet, so its middle too
    let span = (end - start)
        .length()
        .max((at - start).length())
        .max((end - at).length());
    Ok(exact_section([a, b], at, span, tol))
}

/// A face's surface by the motions that carry it onto itself, which decide whether its section
/// across an edge is exactly a circle or a line ([`exact_section`]).
#[derive(Clone, Copy, Debug)]
pub enum Symmetry {
    /// A plane, of unit normal `normal`: turned about any line along its normal, slid along any
    /// line in it.
    Plane { normal: Vec3 },
    /// A sphere: turned about any line through its centre.
    Sphere { centre: Point3 },
    /// A cylinder, a cone or a torus: turned about the line through `origin` along the unit
    /// `axis`; a cylinder is also slid along it.
    Axis {
        origin: Point3,
        axis: Vec3,
        cylinder: bool,
    },
}

/// The symmetry of the face of edge use `u`, by its surface's kind: `None` for a face of no
/// plane, cylinder, cone, sphere or torus kind (a spline, a general surface of revolution).
fn symmetry(b: &crate::Brep, u: EdgeuseId) -> Result<Option<Symmetry>> {
    let Some(face) = eu1::face(b, u)? else {
        return Ok(None);
    };
    let Some(surface) = crate::topology::face::p2::surface(b, face)? else {
        return Ok(None);
    };
    Ok(AnalyticSupport::of(surface).map(|a| match a.implicit() {
        Implicit::Plane { normal, .. } => Symmetry::Plane { normal },
        Implicit::Sphere { centre, .. } => Symmetry::Sphere { centre },
        Implicit::Cone {
            origin,
            axis,
            tan_angle,
            ..
        } => Symmetry::Axis {
            origin,
            axis,
            cylinder: tan_angle == 0.0,
        },
        Implicit::Torus { centre, axis, .. } => Symmetry::Axis {
            origin: centre,
            axis,
            cylinder: false,
        },
    }))
}

/// How far `p` is from the line through `origin` along the unit `axis`.
fn off_line(p: Point3, origin: Point3, axis: Vec3) -> f64 {
    let v = p - origin;
    (v - axis * v.dot(axis)).length()
}

/// Whether the section across an edge between faces of symmetries `faces` is exactly a circle
/// or a line on each face, the same all along the edge: where one motion carries both faces onto
/// themselves and runs along the edge.
///
/// - A turn about one axis: each face is a plane square to it, a sphere centred on it, or a
///   cylinder, cone or torus about it. The edge is then a circle about the axis, the plane
///   square to it at any point holds the axis, and each face's section there is its meridian: a
///   line, or a sphere's or a torus's circle.
/// - A slide along one line: each face is a plane along it or a cylinder whose axis is along it.
///   The edge is then a line along it, and each face's section square to it is a line or the
///   cylinder's circle.
///
/// Any other pair (a cylinder cut by a slanted plane, a cylinder on an ellipse, a sphere off a
/// cylinder's axis) has a section that is no circle or one that varies along the edge.
///
/// Within `tol`, decided at the edge's point `at` from the first face's axis: the other face's
/// axis, normal or centre is within `tol` of it at `at`'s foot on it and as far along it as
/// `at` is from it (where a tilt moves the edge's circle most), and for a slide over `span`,
/// the most the edge's ends and middle are apart.
pub fn exact_section(faces: [Symmetry; 2], at: Point3, span: f64, tol: f64) -> bool {
    let axis_of = |f: &Symmetry| match *f {
        Symmetry::Axis { origin, axis, .. } => Some((origin, axis)),
        _ => None,
    };
    let Some((origin, axis)) = faces.iter().find_map(axis_of) else {
        // planes and spheres: two planes, a plane and a sphere (about the line through its
        // centre along the plane's normal) and two spheres (about the line through both
        // centres) share a turn
        return true;
    };
    let foot = origin + axis * (at - origin).dot(axis);
    let reach = (at - foot).length();
    let turns = reach > tol
        && faces.iter().all(|f| match *f {
            Symmetry::Plane { normal } => normal.cross(axis).length() * reach <= tol,
            Symmetry::Sphere { centre } => off_line(centre, origin, axis) <= tol,
            Symmetry::Axis {
                origin: o, axis: a, ..
            } => [foot, foot + axis * reach]
                .iter()
                .all(|&p| off_line(p, o, a) <= tol),
        });
    let slides = || {
        span > tol
            && faces.iter().all(|f| match *f {
                Symmetry::Plane { normal } => normal.dot(axis).abs() * span <= tol,
                Symmetry::Sphere { .. } => false,
                Symmetry::Axis {
                    axis: a, cylinder, ..
                } => cylinder && a.cross(axis).length() * span <= tol,
            })
    };
    turns || slides()
}

/// Whether a tangent chain whose edges' offsets on curves are `members` (in the sizes' frame,
/// `None` for an edge that keeps its straight section) takes them: one decision for the whole
/// chain, the same from each of its edges. Every edge has them and they agree: each offset's
/// spread over the chain is at most `tol`.
pub fn chain_takes_curved(members: impl IntoIterator<Item = Option<[f64; 2]>>, tol: f64) -> bool {
    let mut low = [f64::INFINITY; 2];
    let mut high = [f64::NEG_INFINITY; 2];
    for member in members {
        let Some(r) = member else {
            return false;
        };
        for ((lo, hi), x) in low.iter_mut().zip(high.iter_mut()).zip(r) {
            *lo = lo.min(x);
            *hi = hi.max(x);
        }
    }
    low.iter().zip(high).all(|(lo, hi)| hi - lo <= tol)
}

/// Whether edge use `u` bounds a face on a plane.
pub fn on_plane(b: &crate::Brep, u: EdgeuseId) -> Result<bool> {
    let Some(face) = eu1::face(b, u)? else {
        return Ok(false);
    };
    Ok(crate::topology::face::p2::surface(b, face)?
        .is_some_and(|s| matches!(s.kind(), SurfaceKind::Plane(_))))
}

/// The wedge edge `index`'s chamfer is measured at. `wedges` are the edges' wedges (at their
/// middles, or where narrowest on a closed chain with no planar edge of its size),
/// `between_planes` which edges lie between two planes, `alike` which edges are one chamfer
/// with it (its tangent chain's, of its size).
///
/// An edge between planes keeps its own wedge: it holds there all along, so the sizes do. On
/// any other edge the wedge is the chain's edges' between planes, so its offsets are theirs;
/// where those differ no one pair of offsets holds the sizes on them all, and the edge keeps
/// its own and reports the conflicting planar wedges. Without a planar reference it is the
/// narrowest of the chain, whose offsets are the smallest, so
/// the setbacks are nowhere much past the sizes asked; unequal sizes can fold at it
/// ([`unfolded_wedge`]).
pub fn chain_wedge(
    wedges: &[f64],
    between_planes: &[bool],
    index: usize,
    alike: impl Fn(usize) -> Result<bool>,
) -> Result<(f64, bool)> {
    let own = wedges
        .get(index)
        .copied()
        .ok_or_else(|| defect(OP_ALONG, ONE_PER_EDGE))?;
    if between_planes.get(index).copied().unwrap_or(false) {
        return Ok((own, false));
    }
    let mut anchor: Option<f64> = None;
    let mut narrowest = own;
    for (other, (&w, &planes)) in wedges.iter().zip(between_planes).enumerate() {
        if !alike(other)? {
            continue;
        }
        if w < narrowest {
            narrowest = w;
        }
        if planes {
            // the rounding of an angle measured from two unit vectors
            let room = 64.0 * f64::EPSILON / det::sin(w);
            match anchor {
                Some(a) if (a - w).abs() > room => return Ok((own, true)),
                Some(_) => {}
                None => anchor = Some(w),
            }
        }
    }
    Ok((anchor.unwrap_or(narrowest), false))
}

/// Whether every planar edge in the same chamfer chain produces offsets within `tol` of the
/// first planar edge's offsets. Tiny sketch or boolean plane-normal noise can exceed
/// [`chain_wedge`]'s machine-epsilon check while shifting the chamfer offsets by orders of
/// magnitude less than the body's modeling tolerance; keeping the constant-offset anchor
/// avoids dropping exact analytic blend surfaces for station-wise procedural surfaces.
pub fn planar_anchor_within_tolerance(
    wedges: &[f64],
    between_planes: &[bool],
    size: ChamferSize,
    tol: f64,
    alike: impl Fn(usize) -> Result<bool>,
) -> Result<Option<f64>> {
    let mut anchor: Option<(f64, [f64; 2])> = None;
    for (other, (&w, &planes)) in wedges.iter().zip(between_planes).enumerate() {
        if !planes || !alike(other)? {
            continue;
        }
        let Ok(def) = ChamferDefinition::new(size, w) else {
            return Ok(None);
        };
        let Ok(offsets) = def.offsets() else {
            return Ok(None);
        };
        match anchor {
            None => anchor = Some((w, offsets)),
            Some((_, [a0, a1])) => {
                let [o0, o1] = offsets;
                if (a0 - o0).abs() > tol || (a1 - o1).abs() > tol {
                    return Ok(None);
                }
            }
        }
    }
    Ok(anchor.map(|(w, _)| w))
}

/// Whether the measured wedges of an unanchored chamfer chain require equal-setback offsets
/// that differ by more than `tol`. When they agree within `tol` (including tiny fitting noise
/// on constant-wedge curved rims), the chain keeps a single constant offset; when they differ
/// (such as a sphere-cut rim crossing from a flat face onto rounds, #30528), solving the
/// setback at every station avoids shrinking the wider-wedge edges to the narrowest edge's
/// offset.
pub fn unanchored_chain_offsets_vary(
    wedges: &[f64],
    on_chain: &[usize],
    size: ChamferSize,
    tol: f64,
) -> Result<bool> {
    let mut r_min = f64::INFINITY;
    let mut r_max = f64::NEG_INFINITY;
    for &other in on_chain {
        let w = wedges
            .get(other)
            .copied()
            .ok_or_else(|| defect(OP_ALONG, ONE_PER_EDGE))?;
        if let Ok([r, _]) = ChamferDefinition::new(size, w).and_then(|c| c.offsets()) {
            r_min = r_min.min(r);
            r_max = r_max.max(r);
        }
    }
    Ok(r_min.is_finite() && r_max.is_finite() && r_max - r_min > tol)
}

/// The wedge a chamfer of setbacks `setbacks` is measured at, on a chain measured at `narrowest`
/// whose faces open to `widest`: `narrowest`, or the least wedge past it at which no station
/// folds. Measured at `a`, the setback along a face at wedge `w` is `(d_1 - d_2 cos a + (d_2 -
/// d_1 cos a) cos w) / (sin a sin w)` ([`ChamferDefinition::of_offsets`]), which falls as `w`
/// grows; `sin a <= 1`, so it is at least `margin` where the numerator is at least `margin sin
/// w`, a bound on `cos a` for each of the two faces. The numerator's form never folds equal
/// setbacks. The bound stops at `widest`, where the setbacks are as asked.
pub fn unfolded_wedge(narrowest: f64, setbacks: [f64; 2], widest: f64, margin: f64) -> f64 {
    let [d1, d2] = setbacks;
    let (sin_w, cos_w) = det::sin_cos(widest);
    let mut most = 1.0_f64;
    for (a, b) in [(d1, d2), (d2, d1)] {
        let across = b + a * cos_w;
        if across > 0.0 {
            most = most.min((a + b * cos_w - margin * sin_w) / across);
        }
    }
    // clamp: constant bounds, the lower below the upper (cannot panic)
    let least = det::acos(most.clamp(-1.0, 1.0));
    narrowest.max(least.min(widest))
}

/// The wedge between the faces of edge `id` where it is narrowest along the edge
/// ([`narrowest_wedge_station`]), to within about one edge tolerance of a chamfer of `size`'s
/// offsets: the search's gap on the normals' cosine is the edge's tolerance over twice the
/// size's reach; that gap is given with the wedge. `None` where the faces cannot be enclosed (a
/// trim curve that is no B-spline, a face with no net, a normal whose side cannot be told) or
/// the station's binormals cannot be evaluated (an end at a pole): the edge keeps its middle's.
pub fn narrowest_wedge(
    k: &Kernel,
    b: &mut crate::Brep,
    id: EdgeId,
    size: ChamferSize,
) -> Result<Option<(f64, f64)>> {
    let reach = size.right_wedge_reach();
    let gap = edge::tolerance(b, id)? / (2.0 * reach);
    if !(gap.is_finite() && gap > 0.0) {
        return Ok(None);
    }
    let t = match narrowest_wedge_station(k, b, id, gap) {
        Ok(t) => t,
        Err(e) if e.is_cancelled() => return Err(e),
        Err(_) => return Ok(None),
    };
    let u0 = edge::blend_edgeuse(k, b, id)?
        .ok_or_else(|| defect(OP_ALONG, "the edge's blend edge use was found above"))?;
    let u1 = eu1::radial(b, u0)?.ok_or_else(|| defect(OP_ALONG, RADIAL_OF_BLENDABLE))?;
    match wedge_at(k, b, u0, u1, t) {
        Ok(w) => Ok(Some((w, gap))),
        Err(e) if e.is_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// The wedge between the faces of edge `id` where it is widest along the edge
/// ([`widest_wedge_station`]), as [`narrowest_wedge`] gives the narrowest; `None` where that
/// gives none.
///
/// # Errors
///
/// Those of the topology reads; a cancellation.
pub fn widest_wedge(
    k: &Kernel,
    b: &mut crate::Brep,
    id: EdgeId,
    size: ChamferSize,
) -> Result<Option<f64>> {
    let gap = edge::tolerance(b, id)? / (2.0 * size.right_wedge_reach());
    if !(gap.is_finite() && gap > 0.0) {
        return Ok(None);
    }
    let measured = widest_wedge_station(k, b, id, gap).and_then(|t| {
        let u0 = edge::blend_edgeuse(k, b, id)?
            .ok_or_else(|| defect(OP_ALONG, "the edge's blend edge use was found above"))?;
        let u1 = eu1::radial(b, u0)?.ok_or_else(|| defect(OP_ALONG, RADIAL_OF_BLENDABLE))?;
        wedge_at(k, b, u0, u1, t)
    });
    match measured {
        Ok(w) => Ok(Some(w)),
        Err(e) if e.is_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// The wedges of edge `id` a chamfer of `size` is checked at for varying along it: its middle
/// (`middle`, measured already), its two ends and its narrowest ([`narrowest_wedge`]); only the
/// middle for an edge whose section is the same all along it ([`exact_section`]: its wedge is
/// constant).
/// A wedge that cannot be read there is left out.
///
/// # Errors
///
/// Those of the topology reads and the narrowest wedge's search; a cancellation.
pub fn wedge_samples(
    k: &Kernel,
    b: &mut crate::Brep,
    id: EdgeId,
    size: ChamferSize,
    middle: Option<f64>,
) -> Result<Vec<f64>> {
    let mut out: Vec<f64> = middle.into_iter().collect();
    let Some(u0) = edge::blend_edgeuse(k, b, id)? else {
        return Ok(out);
    };
    let Some(u1) = eu1::radial(b, u0)? else {
        return Ok(out);
    };
    // a section that is exactly a circle or a line on each face and the same all along the
    // edge (`exact_section`, from the faces' kinds) has one wedge all along it
    if let (Some(fa), Some(fb)) = (symmetry(b, u0)?, symmetry(b, u1)?) {
        let interval = b.edge(id)?.interval;
        let o = BinormalOptions::default();
        let mut point =
            |t: f64| -> Result<Point3> { Ok(evaluate_binormal(k, b, u0, t, false, &o)?.point) };
        let (start, at, end) = (
            point(interval.evaluate(0.0))?,
            point(interval.evaluate(0.5))?,
            point(interval.evaluate(1.0))?,
        );
        let span = (end - start)
            .length()
            .max((at - start).length())
            .max((end - at).length());
        if exact_section([fa, fb], at, span, b.tolerance()) {
            return Ok(out);
        }
    }
    let interval = b.edge(id)?.interval;
    for t in [interval.evaluate(0.0), interval.evaluate(1.0)] {
        match wedge_at(k, b, u0, u1, t) {
            Ok(w) => out.push(w),
            Err(e) if e.is_cancelled() => return Err(e),
            Err(_) => {}
        }
    }
    if let Some((w, _)) = narrowest_wedge(k, b, id, size)? {
        out.push(w);
    }
    Ok(out)
}

/// The edges (indices into `edges`) not between planes that hold their size with one offset of
/// their own, where an edge between planes on their chain, of their size, asks for another: the
/// offsets at the edge's wedge are the same all along it to within half the body's tolerance
/// ([`wedge_samples`] and [`widest_wedge_bound`]), and differ by more from those at the planar
/// edge's. `flags` are which edges lie between planes and which are knife edges. An edge whose
/// widest wedge cannot be bounded is left out: it takes the chain's offset, as before.
///
/// # Errors
///
/// Those of the topology reads; a cancellation.
pub fn steady_beside_planes<C: PartialEq>(
    k: &Kernel,
    b: &mut crate::Brep,
    edges: &[EdgeId],
    sizes: &[ChamferSize],
    chains: &[C],
    flags: [&[bool]; 2],
    wedges: &[f64],
) -> Result<Vec<usize>> {
    let [planes, knife] = flags;
    let tol = 0.5 * b.tolerance();
    let offsets = |size: ChamferSize, w: f64| {
        ChamferDefinition::new(size, w)
            .and_then(|c| c.offsets())
            .ok()
    };
    let apart =
        |[a0, a1]: [f64; 2], [b0, b1]: [f64; 2]| (a0 - b0).abs() > tol || (a1 - b1).abs() > tol;
    let mut out = Vec::new();
    for (index, (&id, &own)) in edges.iter().zip(wedges).enumerate() {
        let is = |list: &[bool], i: usize| list.get(i).copied().unwrap_or(false);
        if is(planes, index) || is(knife, index) {
            continue;
        }
        let size = value(OP_ALONG, sizes, index)?;
        let Some(here) = offsets(size, own) else {
            continue;
        };
        let mut other_offset = false;
        for (other, &w) in wedges.iter().enumerate() {
            other_offset |= is(planes, other)
                && chains.get(other) == chains.get(index)
                && value(OP_ALONG, sizes, other)? == size
                && offsets(size, w).is_some_and(|there| apart(here, there));
        }
        if !other_offset {
            continue;
        }
        let mut along = wedge_samples(k, b, id, size, Some(own))?;
        let gap = edge::tolerance(b, id)? / (2.0 * size.right_wedge_reach());
        match widest_wedge_bound(k, b, id, gap) {
            Ok(widest) => along.push(widest.wedge),
            Err(e) if e.is_cancelled() => return Err(e),
            Err(_) => continue,
        }
        if along
            .iter()
            .all(|&w| offsets(size, w).is_some_and(|there| !apart(here, there)))
        {
            out.push(index);
        }
    }
    Ok(out)
}

/// Whether an edge of `edges` off the chain `on_chain` (indices into `edges`) has a face one of
/// the chain's edges has: another blend of the call shares a face with the chain.
///
/// # Errors
///
/// Those of the topology reads.
pub fn shares_a_face_with_another(
    b: &crate::Brep,
    edges: &[EdgeId],
    on_chain: &[usize],
) -> Result<bool> {
    let mut chain_faces = Vec::new();
    for &i in on_chain {
        if let Some(&id) = edges.get(i) {
            chain_faces.extend(edge::faces(b, id, None)?);
        }
    }
    for (i, &id) in edges.iter().enumerate() {
        if on_chain.contains(&i) {
            continue;
        }
        if edge::faces(b, id, None)?
            .iter()
            .any(|f| chain_faces.contains(f))
        {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Whether both faces of edge `id` are of a kind a chamfer held station by station is built
/// between (`LinearCrossSectionFsg::definition_surface`'s supports: planes, B-splines,
/// revolved and extruded surfaces, cones, spheres and tori). A face with no surface is not.
///
/// # Errors
///
/// Those of the topology reads.
pub fn station_supports(b: &crate::Brep, id: EdgeId) -> Result<bool> {
    use crate::surface::surface::SurfaceKind;
    for face in edge::faces(b, id, None)? {
        let Some(surface) = crate::topology::face::p2::surface(b, face)? else {
            return Ok(false);
        };
        if !matches!(
            surface.kind(),
            SurfaceKind::Plane(_)
                | SurfaceKind::BSpline(_)
                | SurfaceKind::SurfOfRevolution(_)
                | SurfaceKind::SurfOfExtrusion(_)
                | SurfaceKind::Cone(_)
                | SurfaceKind::Sphere(_)
                | SurfaceKind::Torus(_)
        ) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The wedge between the faces of edge uses `u0`, `u1` at parameter `t` of their edge.
pub fn wedge_at(
    k: &Kernel,
    b: &mut crate::Brep,
    u0: EdgeuseId,
    u1: EdgeuseId,
    t: f64,
) -> Result<f64> {
    let o = BinormalOptions::default();
    let b0 = evaluate_binormal(k, b, u0, t, false, &o)?
        .binormal
        .unitize()?;
    let b1 = evaluate_binormal(k, b, u1, t, false, &o)?
        .binormal
        .unitize()?;
    // clamp: constant bounds, the lower below the upper (cannot panic)
    Ok(det::acos(b0.dot(b1).clamp(-1.0, 1.0)))
}
