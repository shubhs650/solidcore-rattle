// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p8` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::topology::brep::p8::*;
use crate::methods::*;

use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, ErrorKind, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::point_set::{PointContainment, PointSequence};
use crate::geom::solution_array::{SolutionArray, SolutionType, SortKey};
use crate::geom::tol::{self, SmallTopoType};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p1 as qf1;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p3::{self, DeleteFaceOptions};
use crate::topology::brep::p5::{self, EdgeInFace};
use crate::topology::brep::p7::{self, FaceCurvesInput};
use crate::topology::brep::{p1, p9};
use crate::topology::edge::NotifyEnv;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse;
use crate::topology::topology_traverser::Marks;
use crate::topology::trimming_tools::curve_loops::{
    CurveIntersections, CurveKey, CurveLoops, IsoXSectSegment, LoopObject, StoreDomains,
};
use crate::topology::trimming_tools::{find_outer_loops, loop_polygon};
use crate::topology::vertex;
use crate::topology::{Brep, EdgeId, FaceId, LoopId, RegionId, ShellId, VertexId};

pub const OP: &str = "topology::brep::p8";

/// A face made by [`create_face_in_region_from_surface`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaceInRegion {
    /// `rpNewShell`: the new shell [`p7::make_face_with_curves`] reports, if any.
    pub shell: Option<ShellId>,
    /// `rpNewFace`.
    pub face: FaceId,
}

/// The faces made by [`create_faces_with_curves`] and [`make_faces_with_curves`].
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct NewFaces {
    /// `rpNewRegion` (`MakeFacesWithCurves` only): the region split off, if any.
    pub region: Option<RegionId>,
    /// `rpNewShell`: the new shell, if any.
    pub shell: Option<ShellId>,
    /// `rResultingFaces` / `rNewFaces`.
    pub faces: Vec<FaceId>,
    /// (not upstream; [`create_faces_with_curves`] only) The edge made from each curve,
    /// in the order of the curves given.
    pub curve_edges: Vec<Option<EdgeId>>,
}

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// `v[i]`, which upstream reads unchecked.
pub fn at<T>(v: &[T], i: usize) -> Result<&T> {
    v.get(i)
        .ok_or_else(|| invalid("index past the input arrays"))
}

/// `SmTemporaryChangeValue<SmBoolean>(m_bEditingEnabled, TRUE)` around `f`.
pub fn with_editing<R>(b: &mut Brep, f: impl FnOnce(&mut Brep) -> Result<R>) -> Result<R> {
    let saved = b.editing_enabled();
    b.set_editing_enabled(true);
    let r = f(b);
    b.set_editing_enabled(saved);
    r
}

/// `SER(SM_ERR)` after a failed call: the cause `cause` builds from the class of the call's
/// error, with that error as its cause and status `SM_ERR`, so the failure takes its class
/// from the error it caught; [`SolidError::Unported`] goes through.
pub fn caused(cause: fn(ErrorKind) -> TopologyFailure) -> impl Fn(SolidError) -> SolidError {
    move |e| {
        if e.is_unported_or_cancelled() {
            e
        } else {
            Failure::new(OP, cause(e.kind())).caused_by(e).into_error()
        }
    }
}

/// A topology failure of p8 ([`SolidError::topology`]).
pub fn failure(cause: TopologyFailure) -> SolidError {
    SolidError::topology(OP, cause)
}

/// A defect ([`TopologyFailure::Defect`]) with the status `status` of the site it replaces.
pub fn defect(why: &'static str, status: i32) -> SolidError {
    Failure::new(OP, TopologyFailure::Defect { why })
        .with_status(status)
        .into_error()
}

/// `if(SM_SUCCESS != CreatePlaneWith3DCurves(..)) return SM_ERR`: `SM_ERR`, except that
/// [`SolidError::Unported`] and [`SolidError::InvalidInput`] (the port's marker of an
/// input upstream mishandles, e.g. `FindOuterLoops`' zero-area loop, UB-119) go through.
pub fn plane_failed(e: SolidError) -> SolidError {
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => e,
        other => caused(|class| TopologyFailure::NoPlaneThroughCurves { class })(other),
    }
}

/// Split collapsed interior knot iso curves after the ordinary continuity splits.
/// On the whole sweep a rail may move along lines and collapse only at a bend.
/// A patch whose iso curves collapse at every knot in a direction, its first and
/// last included, is thinner than the tolerance across that direction: it has no
/// pole there to keep on a boundary, and it is left whole.
pub fn split_pole_lines(k: &Kernel, surface: Surface, tolerance: f64) -> Result<Vec<Surface>> {
    let mut parts = vec![surface];
    for direction in [SurfParamType::U, SurfParamType::V] {
        let mut split = Vec::new();
        for mut part in parts {
            let mut poles = Vec::new();
            if let SurfaceKind::BSpline(net) = part.kind() {
                let (knots, _) = net.knots(direction, None)?;
                let mut collapsed = Vec::new();
                for &parameter in &knots {
                    collapsed.push(iso_collapses(k, net, direction, parameter, tolerance)?);
                }
                if !collapsed.iter().all(|&c| c) {
                    let last = knots.len().saturating_sub(1);
                    for (index, (&parameter, &c)) in knots.iter().zip(&collapsed).enumerate() {
                        if c && index > 0 && index < last {
                            poles.push(parameter);
                        }
                    }
                }
            }
            for parameter in poles {
                let (left, right) = part.split_at(k, parameter, direction)?;
                split.push(left);
                part = right;
            }
            split.push(part);
        }
        parts = split;
    }
    Ok(parts)
}

/// Whether the iso curve of `net` at `parameter` in `direction` lies within `tolerance`
/// of one point. Positive rational basis functions sum to one, so the control points
/// bound the entire iso curve, including between knots.
fn iso_collapses(
    k: &Kernel,
    net: &crate::nurbs::b_spline_surface::BSplineSurface,
    direction: SurfParamType,
    parameter: f64,
    tolerance: f64,
) -> Result<bool> {
    use crate::nurbs::b_spline_surface::p2::IsoCurveOptions;

    let iso = net
        .create_iso_parametric_curve(k, direction, parameter, IsoCurveOptions::default())?
        .curve
        .canonical()?;
    let Some(anchor) = iso.control_points.first() else {
        return Ok(false);
    };
    Ok(iso.weights.iter().all(|w| w.is_finite() && *w > 0.0)
        && iso.control_points.iter().all(|p| {
            let gap = anchor.distance(*p);
            gap.is_finite() && gap <= tolerance
        }))
}

/// The faces [`create_planar_faces_with_3d_curves_and_edges`] makes, and the edge made
/// from each curve with that curve's index.
pub type PlanarFacesAndEdges = (Vec<FaceId>, Vec<(EdgeId, usize)>);

/// A vertex loop's point and its parameters on the piece of the surface it lies on.
#[derive(Debug, Clone, Copy)]
pub struct LoopPoint {
    at: Point3,
    uv: Point2,
}

/// (not upstream, solidcraft#31818) The vertex loop points `points` of a creased surface split
/// into `pieces`, each given to the first piece it lies on (dropped onto it within `zone_tol`)
/// among those a loop was assigned to (`which_piece`, a loop's piece by index), so it becomes
/// a vertex loop of a face on that piece. Upstream gives them all to the first face made,
/// whichever piece they lie on, and a point on a later piece becomes a vertex loop of a face
/// whose surface does not reach it. A point on the crease lies on both pieces and goes to the
/// first.
///
/// # Errors
///
/// [`TopologyFailure::LoopPointOffSurface`] for a point on none of those pieces; those of
/// the pieces' domains and of the drops.
pub fn loop_points_by_piece(
    k: &Kernel,
    pieces: &[Surface],
    which_piece: &[usize],
    points: &[Point3],
    zone_tol: f64,
) -> Result<Vec<Vec<LoopPoint>>> {
    let mut by_piece: Vec<Vec<LoopPoint>> = vec![Vec::new(); pieces.len()];
    for &p in points {
        let mut nearest = f64::INFINITY;
        let mut on = None;
        for (ii, piece) in pieces.iter().enumerate() {
            // a piece no loop was given makes no face to hold the point
            if !which_piece.contains(&ii) {
                continue;
            }
            let domain = piece.natural_uv_domain_with_nurb(k)?;
            let dropped =
                piece.drop_point::<NoObject>(k, p, &domain, &DropPointOptions::default())?;
            if dropped.gap <= zone_tol {
                on = Some((ii, dropped.result_uv));
                break;
            }
            nearest = nearest.min(dropped.gap);
        }
        let Some((held, uv)) = on.and_then(|(ii, uv)| Some((by_piece.get_mut(ii)?, uv))) else {
            return Err(failure(TopologyFailure::LoopPointOffSurface {
                at: [p.x, p.y, p.z],
                gap: nearest,
            }));
        };
        held.push(LoopPoint { at: p, uv });
    }
    Ok(by_piece)
}

/// (not upstream, solidcraft#31818) The vertex loop points `points` of one piece, each given
/// to the group whose outer loop it lies in ([`loop_polygon_about`] the point). `curves` and
/// `loops` are [`find_outer_loops`]'s output, `group_counts` the loops in each group, `norm`
/// the plane's normal and `in_uv` whether the curves are parameter curves. With one group,
/// and for a point in no outer loop, the first group takes it, as upstream's first face does.
///
/// # Errors
///
/// Those of the polygons and the containment tests.
#[allow(clippy::too_many_arguments)]
pub fn loop_points_by_group(
    k: &Kernel,
    store: &[Curve],
    curves: &[usize],
    loops: &CurveLoops,
    group_counts: &[usize],
    points: Vec<LoopPoint>,
    norm: Vec3,
    in_uv: bool,
    tol: f64,
) -> Result<Vec<Vec<Point3>>> {
    let mut by_group: Vec<Vec<Point3>> = vec![Vec::new(); group_counts.len()];
    if points.is_empty() {
        return Ok(by_group);
    }
    if group_counts.len() < 2 {
        if let Some(first) = by_group.first_mut() {
            first.extend(points.iter().map(|p| p.at));
        }
        return Ok(by_group);
    }
    // each group's outer loop, the first of its loops
    let mut outer_loops: Vec<std::ops::Range<usize>> = Vec::new();
    let mut counts = loops.loop_counts.iter();
    let mut start = 0usize;
    for &n in group_counts {
        let outer = start;
        let mut outer_end = start;
        for (ll, &count) in counts.by_ref().take(n).enumerate() {
            start += count;
            if ll == 0 {
                outer_end = start;
            }
        }
        outer_loops.push(outer..outer_end);
    }
    for p in points {
        let at = if in_uv {
            Point3::new(p.uv.x, p.uv.y, 0.0)
        } else {
            p.at
        };
        let mut holder = 0usize;
        for (ii, outer) in outer_loops.iter().enumerate() {
            // the loop seen along the normal, in the plane through the point: a curved
            // piece's point may stand outside its loop's box
            let flat = loop_polygon_about(
                k,
                store,
                curves,
                &loops.orients,
                outer.clone(),
                (at, norm),
                in_uv,
                tol,
            )?
            .into_iter()
            .map(|q| q - norm * (q - at).dot(norm))
            .collect();
            let mut polygon = PointSequence::new(flat, tol, true, Some(&mut norm.clone()));
            if polygon.point_containment(at)? != PointContainment::Outside {
                holder = ii;
                break;
            }
        }
        if let Some(held) = by_group.get_mut(holder) {
            held.push(p.at);
        }
    }
    Ok(by_group)
}

/// (not upstream, solidcraft#31818) The closed polygon of a loop (as [`loop_polygon`] takes
/// it) that stands on the same side of the point `at`, seen along `norm`, as the loop itself:
/// a chord stands for a piece of a curve only where the box of the piece's hull does not hold
/// the point, so curve and chord pass it alike. A piece whose box holds it is halved, until
/// the box is within `tol`: the point is on the loop then, as its polygon finds. (The chords
/// of [`loop_polygon`] turn by up to 15 degrees; a point between one and its arc was taken to
/// be on the other side of the loop.) A curve whose hull is not certain keeps those chords.
///
/// # Errors
///
/// Those of [`loop_polygon`] and of a parameter curve's copy.
#[allow(clippy::too_many_arguments)]
fn loop_polygon_about(
    k: &Kernel,
    store: &[Curve],
    curves: &[usize],
    orients: &[OrientType],
    span: std::ops::Range<usize>,
    (at, norm): (Point3, Vec3),
    in_uv: bool,
    tol: f64,
) -> Result<Vec<Point3>> {
    // two directions across the normal
    let across = if norm.x.abs() < 0.5 { Vec3::X } else { Vec3::Y };
    let e1 = norm.cross(across).unitize_or_z();
    let e2 = norm.cross(e1).unitize_or_z();
    let mut polygon = Vec::new();
    for jj in span {
        let curve = store
            .get(*self::at(curves, jj)?)
            .ok_or_else(|| invalid("curve store"))?;
        let copy = if in_uv {
            // (a 2D curve has no hull points)
            p1::uv_copy_3d(curve)?
        } else {
            Some(curve.clone())
        };
        let Some(mut points) = copy.and_then(|c| chords_about(&c, at, [e1, e2], tol)) else {
            polygon.extend(loop_polygon(k, store, curves, orients, jj..jj + 1)?);
            continue;
        };
        if *self::at(orients, jj)? == OrientType::Opposite {
            points.reverse();
        }
        polygon.extend(points);
    }
    Ok(polygon)
}

/// The ends of the chords of [`loop_polygon_about`] for one 3D curve, along its parameter;
/// `axes` are two unit vectors across the direction the point is seen along. `None` where a
/// piece's hull is not certain.
fn chords_about(curve: &Curve, at: Point3, axes: [Vec3; 2], tol: f64) -> Option<Vec<Point3>> {
    let whole = curve.natural_interval();
    let mut ends = Vec::new();
    // the pieces still to read, the next one last
    let mut pending = vec![(whole.min(), whole.max())];
    while let Some((p, q)) = pending.pop() {
        let hull = curve.piece_hull_points(&Extent1d::from_min_max(p, q))?;
        let mut holds = true;
        let mut size = 0.0_f64;
        for axis in axes {
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for &(point, error) in &hull {
                let x = (point - at).dot(axis);
                // (a unit axis takes at most sqrt 3 times the error of each coordinate)
                lo = lo.min(x - 2.0 * error);
                hi = hi.max(x + 2.0 * error);
            }
            if !(lo.is_finite() && hi.is_finite()) {
                return None;
            }
            holds &= lo <= 0.0 && hi >= 0.0;
            size = size.max(hi - lo);
        }
        let m = 0.5 * (p + q);
        // (a box of sides `tol / 2` round the point has its piece's ends within `tol` of it)
        if holds && size > 0.5 * tol && p < m && m < q {
            pending.push((m, q));
            pending.push((p, m));
            continue;
        }
        if ends.is_empty() {
            ends.push(hull.first()?.0);
        }
        ends.push(hull.last()?.0);
    }
    Some(ends)
}

/// Each curve of `input` its loop runs reversed ([`OrientType::Opposite`]) turned into a
/// reversed copy run forwards ([`OrientType::Same`]): the same loops, every curve running
/// the loop's way. A curve that can't be reversed (an iso or composite curve) is kept as it
/// is (#31814).
pub fn forwards(k: &Kernel, input: &mut FaceCurvesInput) -> Result<()> {
    let curves: Vec<Option<&mut Curve>> = match (input.uv_curves.as_mut(), input.curves_3d.as_mut())
    {
        (Some(uv), _) => uv.iter_mut().map(Some).collect(),
        (None, Some(c3)) => c3.iter_mut().map(Option::as_mut).collect(),
        (None, None) => return Ok(()),
    };
    for (curve, orient) in curves.into_iter().zip(input.orientations.iter_mut()) {
        let Some(curve) = curve.filter(|_| *orient == OrientType::Opposite) else {
            continue;
        };
        let mut reversed = curve.clone();
        let interval = reversed.natural_interval();
        match reversed.reverse_parameterization(k, &interval) {
            Ok(_) => {
                *curve = reversed;
                *orient = OrientType::Same;
            }
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => {}
        }
    }
    Ok(())
}

/// `SmTol::MapTo1d(tol, param, curve)`: `tol` over the curve's first derivative at
/// `param` (its `Evaluate` status ignored: a zero derivative then).
pub fn map_curve_tol_to_1d(k: &Kernel, curve: &Curve, tol_3d: f64, param: f64) -> Result<f64> {
    let deriv = ignored(curve.evaluate(k, param, 1, true, true))?
        .and_then(|d| d.get(1).copied())
        .unwrap_or(Vec3::new(0.0, 0.0, 0.0));
    Ok(tol::map_to_1d(tol_3d, deriv, &curve.natural_interval()))
}
