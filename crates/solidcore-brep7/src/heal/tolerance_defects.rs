// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::tolerance_defects` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::heal::tolerance_defects::*;
pub(crate) use ::solidcore_brep6::heal::tolerance_defects::*;
use crate::methods::*;

use std::collections::{BTreeMap, BTreeSet};
use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};

use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::{as_b_spline, Nurbs as SurfaceNet};
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::p2::foot_angle;
use crate::curve::ellipse::Ellipse;
use crate::curve::line::Line;
use crate::error::EntityRef;
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::next_up;
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::nurbs_enclosure::nurbs_partials_over_box;
use crate::geom::tol::{is_zero_to_tol, ZONE_TOL_3D};
use crate::geom::vector2d::Point2;
use crate::heal::stitch::bounds;
use crate::kernel::Kernel;
use crate::math::{det, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::p2::ControlPointForm;
use crate::nurbs::b_spline_curve::p3::{is_zero_speed_tangent_end, EdgeEnds, COSINE_TOL};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::crv_basic::Curve as Nurbs;
use crate::nurbs::geom::Interval as NurbsInterval;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::nurbs_crv::to_euclid;
use crate::query::curve_surface_gap::{curve_face_gap_bound, curve_face_gap_bound_within};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1;
use crate::topology::brep::validation::{check_brep_local, edge_ends, BrepCheck, CheckLevel};
use crate::topology::edge::{self, NotifyEnv};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse as lu1;
use crate::topology::{
    vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, NamingScheme, VertexId, VertexuseId,
};

pub fn try_width(
    k: &mut Kernel,
    b: &mut Brep,
    faces: &[FaceId],
    edges: &[EdgeId],
    target: WidthTarget,
    width: f64,
) -> Result<bool> {
    // Named bodies run both local checks. They can populate caches beyond the
    // target, so retain the normal snapshot and rollback for that path.
    if b.naming() != NamingScheme::Unknown {
        return try_non_regressing_local(k, b, faces, edges, |b| target.set(b, width));
    }

    // local_check returns None before inspecting an unnamed body. Resolve
    // every fallible lookup before writing the scalar or clearing any gaps.
    // Neither setter cascades or changes the vertex-use list.
    let preflight = || -> Result<()> {
        match target {
            WidthTarget::Edge(e) => {
                b.edge(e)?;
            }
            WidthTarget::Vertex(v) => {
                for &vu in &b.vertex(v)?.vertexuses {
                    b.vertexuse(vu)?;
                }
            }
        }
        Ok(())
    };
    match preflight() {
        Ok(()) => {
            target.set(b, width)?;
            Ok(true)
        }
        Err(e) if is_fatal_error(&e) => Err(e),
        Err(_) => Ok(false),
    }
}

/// Runs `edit` on `b` with per-edit snapshot/rollback checking local check non-regression.
/// Returns `Ok(true)` if kept, `Ok(false)` if rolled back.
pub fn try_non_regressing_local(
    k: &mut Kernel,
    b: &mut Brep,
    faces: &[FaceId],
    edges: &[EdgeId],
    edit: impl FnOnce(&mut Brep) -> Result<()>,
) -> Result<bool> {
    b.with_rollback(
        |b| {
            let before = local_check(k, b, faces, edges)?;
            match edit(b) {
                Ok(()) => {}
                Err(e) if is_fatal_error(&e) => return Err(e),
                Err(_) => return Ok(false),
            }
            let after = match local_check(k, b, faces, edges) {
                Ok(c) => c,
                Err(e) if is_fatal_error(&e) => return Err(e),
                Err(_) => return Ok(false),
            };
            let regressed = match (before.as_ref(), after.as_ref()) {
                (Some(before), Some(after)) => after.regressed_from(before),
                _ => false,
            };
            Ok(!regressed)
        },
        |r| matches!(r, Ok(true)),
    )
}

/// Squeezes edge `e` into `target` (by default the midpoint of its two vertices) when every
/// point of it is certified within the edge's tolerance of that point ([`short_edge_bound`]):
/// the vertex with the larger tolerance stays and moves there, the other goes, and every edge
/// that met either is re-ended exactly at the point and certified on its faces (module docs).
/// `Ok(Err(Refusal))`, with nothing changed, when a proof is missing. Run inside an edit
/// ([`crate::topology::brep::p3::edit_brep`]).
///
/// # Errors
///
/// Those of the bounds' reads, of [`crate::topology::brep::p3::squeeze_edge`], of the curve
/// replacement and of the trims' remaking.
pub fn collapse_short_edge(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    e: EdgeId,
    target: Option<Point3>,
) -> Result<std::result::Result<Squeezed, Refusal>> {
    collapse_short_edge_with_defer(k, b, env, e, target, false)
}

/// [`collapse_short_edge`] into `survivor`, one of edge `e`'s two vertices, where it is: the
/// other vertex goes, and only its edges are re-ended and certified; those at `survivor` keep
/// their curves. `Ok(Err(Refusal))`, with nothing changed, when a proof is missing. The
/// observers of `env`'s context hear of the squeeze only once it is kept: a destruction sent
/// before a refusal would name the vertex and edge the rollback restores.
///
/// # Errors
///
/// As [`collapse_short_edge`]; `InvalidInput` for a `survivor` the edge does not end at.
pub fn collapse_short_edge_onto(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    e: EdgeId,
    survivor: VertexId,
) -> Result<std::result::Result<Squeezed, Refusal>> {
    let Some((v, w)) = ends(b, e)? else {
        return Ok(Err(Refusal::Closed));
    };
    let removed = if survivor == v {
        w
    } else if survivor == w {
        v
    } else {
        return Err(invalid("a vertex the edge does not end at"));
    };
    let p = vertex::point(b, survivor)?;
    let held = env.context.as_deref_mut().map(Context::open_candidate);
    // a squeeze that unwinds is refused too
    let out = catch_unwind(AssertUnwindSafe(|| {
        collapse_short_edge_into(k, b, &mut *env, e, survivor, removed, p, false)
    }));
    if let (Some(held), Some(context)) = (held, env.context.as_deref_mut()) {
        context.close_candidate(held, matches!(out, Ok(Ok(Ok(_)))));
    }
    out.unwrap_or_else(|panic| resume_unwind(panic))
}

/// [`collapse_short_edge`] on every edge of `b` whose curve is shorter than its tolerance by
/// its vertices' distance or less, pass after pass (a squeeze changes its neighbours) until a
/// pass squeezes nothing: what was squeezed and what was refused (each edge once, the last
/// refusal). Run inside an edit.
///
/// # Errors
///
/// As [`collapse_short_edge`]; `InvalidInput` past [`MAX_EDGES`] edges.
pub fn collapse_short_edges(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    targets: &[(VertexId, Point3)],
    healed: &mut Healed,
) -> Result<bool> {
    let edges = p1::edges(b, None)?;
    if edges.len() > MAX_EDGES {
        return Err(invalid("more edges than a heal pass takes"));
    }
    let mut any = false;
    // After the first pass, only edges at a vertex the previous pass moved or re-ended an edge
    // at are tried again: a refusal reads only the edges at its own two vertices, so any other
    // would be refused the same way.
    let mut dirty: Option<BTreeSet<VertexId>> = None;
    // each pass that continues removes an edge
    for _ in 0..=edges.len() {
        let mut squeezed = false;
        let mut touched: BTreeSet<VertexId> = BTreeSet::new();
        for e in p1::edges(b, None)? {
            k.check_cancelled(OP)?;
            if b.edge(e).is_err() {
                continue;
            }
            // only edges whose vertices are within its tolerance: the candidates
            let Some((v, w)) = ends(b, e)? else {
                continue;
            };
            if dirty
                .as_ref()
                .is_some_and(|d| !d.contains(&v) && !d.contains(&w))
            {
                continue;
            }
            let d = bounds::points(vertex::point(b, v)?, vertex::point(b, w)?)?;
            if !within(d, edge::tolerance(b, e)?) {
                continue;
            }
            let target = targets
                .iter()
                .find(|(x, _)| *x == v || *x == w)
                .map(|(_, p)| *p);
            match collapse_short_edge_with_defer(k, b, env, e, target, true)? {
                Ok(s) => {
                    // the edge is gone: none of its refusals stands
                    healed.refused_edges.retain(|(x, _)| *x != e);
                    touched.insert(s.survivor);
                    for (n, _) in &s.re_ended {
                        if let (Some(a), Some(c)) = edge::start_end_vertices(b, *n)? {
                            touched.insert(a);
                            touched.insert(c);
                        }
                    }
                    healed.squeezed.push(s);
                    squeezed = true;
                }
                Err(why) => {
                    // a refusal of this squeeze replaces the edge's last; one of a cut stays
                    healed
                        .refused_edges
                        .retain(|(x, why)| *x != e || why.is_cut());
                    healed.refused_edges.push((e, why));
                }
            }
        }
        if !squeezed {
            break;
        }
        any = true;
        dirty = Some(touched);
    }
    // edges since squeezed are not refused
    let live = p1::edges(b, None)?;
    healed.refused_edges.retain(|(e, _)| live.contains(e));
    Ok(any)
}

/// Collapses each face of `b` bounded by two coincident edges between the same two vertices
/// (as [`crate::topology::brep::p3::collapse_zero_area_two_edge_faces_among`] does), once the
/// coincidence is certified (module docs); faces it cannot prove are left and reported. Run
/// inside an edit.
///
/// # Errors
///
/// Those of the bounds' reads and of the collapse.
pub fn collapse_coincident_two_edge_faces(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    healed: &mut Healed,
) -> Result<bool> {
    let mut any = false;
    for f in p1::faces(b, None)? {
        k.check_cancelled(OP)?;
        if b.face(f).is_err() {
            continue;
        }
        let Some(TwoEdgeFace {
            keep,
            gone,
            other,
            reversed,
        }) = two_edge_face(b, f)?
        else {
            continue;
        };
        let tol = edge::tolerance(b, keep)?;
        // a NaN tolerance on either edge refuses too
        if !within(edge::tolerance(b, gone)?, tol) {
            healed.refused_faces.push((f, Refusal::WouldGrow));
            continue;
        }
        let (ik, ig) = (edge::interval(b, keep)?, edge::interval(b, gone)?);
        let d = bounds::curves(
            curve_of(b, keep)?,
            [ik.min(), ik.max()],
            curve_of(b, gone)?,
            if reversed {
                [ig.max(), ig.min()]
            } else {
                [ig.min(), ig.max()]
            },
        );
        let d = match d {
            Ok(d) if d <= tol => d,
            Ok(d) => {
                healed.refused_faces.push((f, Refusal::NotCoincident(d)));
                continue;
            }
            Err(_) => {
                healed
                    .refused_faces
                    .push((f, Refusal::NotCoincident(f64::INFINITY)));
                continue;
            }
        };
        // the kept edge's curve on its own faces and on the face across the other edge
        let c = curve_of(b, keep)?;
        let mut gaps = Vec::new();
        let mut off = None;
        for g in edge::faces(b, keep, None)?.into_iter().chain(other) {
            if g == f {
                continue;
            }
            let gap = match b_spline_of(c) {
                Some(s) => curve_face_gap_bound(k, b, g, s, [ik.min(), ik.max()], tol / 100.0)?,
                None => None,
            };
            match gap {
                Some(x) if x <= GAP_SHARE * tol => gaps.push((g, x)),
                other => {
                    off = Some((g, other));
                    break;
                }
            }
        }
        if let Some((g, gap)) = off {
            healed.refused_faces.push((f, Refusal::KeptOffFace(g, gap)));
            continue;
        }
        // a reversed other edge gets exact trims again before the collapse: its gaps
        let gone_gaps = if reversed {
            match face_gaps_on_edge(k, b, gone)? {
                Ok(g) => Some((gone, g)),
                Err((g, gap)) => {
                    healed.refused_faces.push((f, Refusal::KeptOffFace(g, gap)));
                    continue;
                }
            }
        } else {
            None
        };
        let is_plane = b
            .face(f)?
            .surface
            .as_ref()
            .is_some_and(|s| matches!(s.kind(), SurfaceKind::Plane(_)));
        let mut surviving_faces: Vec<FaceId> = gaps.iter().map(|(g, _)| *g).collect();
        surviving_faces.sort_unstable();
        surviving_faces.dedup();
        match try_certified_edit(
            k,
            b,
            env,
            EditCheckScope {
                watched_edges: &[keep, gone],
                extra_vertices: &[],
                check_faces: &surviving_faces,
                check_edges: &[keep],
                cut: false,
            },
            |k, b, env| {
                // a reversed edge runs the same way as the one kept, exactly (its curve's parameter
                // reversed), its trims made again (the collapse's zero-area test reads them)
                if let Some((gone, gone_gaps)) = &gone_gaps {
                    edge::reverse_orientation(k, b, *gone)?;
                    if let Err(why) = try_remake_trims(k, b, *gone, gone_gaps, false)? {
                        return Ok(Err(why));
                    }
                }
                if is_plane {
                    crate::topology::brep::p3::collapse_certified_two_edge_faces_among(
                        k,
                        b,
                        env,
                        &[f],
                    )?;
                } else {
                    crate::topology::brep::p3::collapse_zero_area_two_edge_faces_among(
                        k,
                        b,
                        env,
                        &[f],
                    )?;
                }
                if b.face(f).is_ok() {
                    return Ok(Err(Refusal::NotZeroArea));
                }
                // the uses the kept edge took over carried the other edge's trims: all made
                // again from the kept edge's curve
                if let Err(why) = try_remake_trims(k, b, keep, &gaps, false)? {
                    return Ok(Err(why));
                }
                Ok(Ok(()))
            },
        )? {
            Ok(()) => {
                healed.collapsed.push((f, d));
                any = true;
            }
            Err(why) => {
                healed.refused_faces.push((f, why));
            }
        }
    }
    Ok(any)
}

/// Installs `trim` on `holder` inside a rollback transaction only if neither `e`'s nor its
/// vertices' tolerances grow and local checks do not regress.
fn install_trim_without_growth(
    k: &mut Kernel,
    b: &mut Brep,
    e: EdgeId,
    f: FaceId,
    holder: EdgeuseId,
    trim: Curve,
    gap: f64,
) -> Result<bool> {
    let tols = snapshot_tolerances(b, &[e], &[])?;
    try_non_regressing_local(k, b, &[f], &[e], |b| {
        eu1::set_uv_trim_curve(
            b,
            holder,
            eu1::UvTrimCurveArg::New(Box::new(trim)),
            gap,
            true,
            None,
        )?;
        if tolerances_grew(b, &tols) {
            return Err(invalid("trim would grow tolerance"));
        }
        Ok(())
    })
}

/// Rebuilds a `CurveKind::Ellipse` edge whose NURB has an internal pole, coincident end control
/// points, or a stale/non-monotonic `SmPolarConversion` table, using its exact analytic placement
/// and radii and certifying movement from the stored conic, vertex endpoints, face gaps, and
/// non-growing tolerances.
fn clean_ellipse_edge(
    k: &mut Kernel,
    b: &mut Brep,
    e: EdgeId,
    env: &mut NotifyEnv<'_>,
    healed: &mut Healed,
) -> Result<bool> {
    let CurveKind::Ellipse(el) = curve_of(b, e)?.kind() else {
        return Ok(false);
    };
    let old_ellipse = el.clone();
    if old_ellipse.base().gw_nurb().is_none() {
        return Ok(false);
    }
    let has_pole = old_ellipse.base().has_internal_pole(k, PIECE_POLE_TOL)?;
    let (bad_start, bad_end) = has_coincident_end_cpts(old_ellipse.base());
    let bad_polar = old_ellipse.polar_converter().has_curve
        && !old_ellipse
            .polar_converter()
            .is_current(k, &old_ellipse, None, ObjectKey(0))?;
    if !has_pole && !bad_start && !bad_end && !bad_polar {
        return Ok(false);
    }

    let can = old_ellipse.canonical();
    let (o, x, y0) = can.position.canonical();
    let y = if can.inside_out { -y0 } else { y0 };
    let circle = old_ellipse.is_circle_class();
    let rx = can.radius_x;
    let ry = if circle { can.radius_x } else { can.radius_y };
    let max_r = rx.abs().max(ry.abs());
    if !(rx.is_finite() && ry.is_finite() && positive(rx) && positive(ry) && positive(max_r)) {
        return Ok(false);
    }

    let ivl = edge::interval(b, e)?;
    let tol = edge::tolerance(b, e)?;
    let (sv, ev) = edge::start_end_vertices(b, e)?;
    let p_start = old_ellipse.base().evaluate_point(ivl.min())?;
    let p_mid = old_ellipse.base().evaluate_point(ivl.evaluate(0.5))?;
    let p_end = old_ellipse.base().evaluate_point(ivl.max())?;

    let angle_deg_at = |p: Point3| -> f64 {
        let d = p - o;
        let dx = d.dot(x);
        let dy = d.dot(y);
        let start_rad = det::atan2(dy / ry, dx / rx);
        let deg = foot_angle(dx, dy, rx, ry, start_rad)
            .to_degrees()
            .rem_euclid(360.0);
        if deg >= 360.0 {
            0.0
        } else {
            deg
        }
    };

    let closed_edge = sv.is_some() && sv == ev && p_start.closer_than(tol, p_end);
    let full_turn = closed_edge
        && (old_ellipse.step_interval().length() >= 359.0 || p_mid.distance(p_start) > 0.5 * max_r);

    let (start_deg, end_deg, seam_snap) = if full_turn {
        let orig_deg = angle_deg_at(p_start);
        let v_tol = match sv {
            Some(v) => vertex::tolerance(b, v)?,
            None => tol,
        };
        let snap_dist = PIECE_POLE_TOL.min(0.5 * v_tol).min(tol);
        let snap_deg = (snap_dist / max_r).to_degrees();
        let nearest_q = (orig_deg / 90.0).round() * 90.0;
        let (mut s_deg, seam_snap) = if (orig_deg - nearest_q).abs() <= snap_deg {
            let d = next_up(max_r * (orig_deg - nearest_q).abs().to_radians());
            (nearest_q, d)
        } else {
            (orig_deg, 0.0)
        };
        if s_deg < 0.0 {
            s_deg += 360.0;
        }
        if s_deg >= 360.0 {
            s_deg -= 360.0;
        }
        (s_deg, s_deg + 360.0, seam_snap)
    } else {
        let a0 = angle_deg_at(p_start);
        let a1 = angle_deg_at(p_mid);
        let a2 = angle_deg_at(p_end);
        let d1 = (a1 - a0).rem_euclid(360.0);
        let d2 = (a2 - a1).rem_euclid(360.0);
        if !positive(d1) || !positive(d2) || d1 + d2 > 360.0 + 1e-6 {
            return Ok(false);
        }
        let span = (d1 + d2).min(360.0 - 1e-9);
        (a0, a0 + span, 0.0)
    };

    if !within(seam_snap, tol) {
        healed
            .refused_edges
            .push((e, Refusal::PieceTooLong(seam_snap)));
        return Ok(false);
    }

    let (placement, deg_ivl) = if full_turn && circle {
        let (rx_axis, ry_axis) = if start_deg == 0.0 {
            (x, y)
        } else if start_deg == 90.0 {
            (y, -x)
        } else if start_deg == 180.0 {
            (-x, -y)
        } else if start_deg == 270.0 {
            (-y, x)
        } else {
            let rad = start_deg.to_radians();
            let (c, s) = (det::cos(rad), det::sin(rad));
            (x * c + y * s, y * c - x * s)
        };
        (
            Axis2Placement::new(o, rx_axis, ry_axis),
            Extent1d::from_min_max(0.0, 360.0),
        )
    } else if full_turn && start_deg == 180.0 {
        (
            Axis2Placement::new(o, -x, -y),
            Extent1d::from_min_max(0.0, 360.0),
        )
    } else {
        (
            Axis2Placement::new(o, x, y),
            Extent1d::from_min_max(start_deg, end_deg),
        )
    };
    let mut rebuilt = if full_turn {
        if circle {
            Ellipse::create_canonical_circle(k, &placement, rx, Some(&deg_ivl), None)?
        } else {
            Ellipse::create_canonical(k, &placement, rx, ry, Some(&deg_ivl), None)?
        }
    } else {
        let mut el_open = if circle {
            Ellipse::new_circle(
                k,
                o,
                x,
                y,
                deg_ivl,
                rx,
                &crate::curve::ellipse::EllipseOptions {
                    dim: 3,
                    nurb: None,
                    inside_out: false,
                },
            )?
        } else {
            Ellipse::new(
                k,
                o,
                x,
                y,
                deg_ivl,
                rx,
                ry,
                &crate::curve::ellipse::EllipseOptions {
                    dim: 3,
                    nurb: None,
                    inside_out: false,
                },
            )?
        };
        el_open.make_open_arc_nurb(k, deg_ivl, 1e-9)?;
        el_open
    };

    if rebuilt.base().gw_nurb().is_none() {
        return Ok(false);
    }
    let (new_bad_s, new_bad_e) = has_coincident_end_cpts(rebuilt.base());
    if rebuilt.base().has_internal_pole(k, PIECE_POLE_TOL)?
        || new_bad_s
        || new_bad_e
        || (rebuilt.polar_converter().has_curve
            && !rebuilt
                .polar_converter()
                .is_current(k, &rebuilt, None, ObjectKey(0))?)
    {
        return Ok(false);
    }

    let new_curve = Curve::from(rebuilt.clone());
    let range = new_curve.natural_interval();

    // Certify image movement from the stored conic BEFORE replacing it.
    let old_c = Curve::from(old_ellipse.base().clone());
    let new_c = Curve::from(rebuilt.base().clone());
    let mut certified_moved: Option<f64> = None;
    for new_range in [[range.min(), range.max()], [range.max(), range.min()]] {
        if let Ok(d) = bounds::curves(&old_c, [ivl.min(), ivl.max()], &new_c, new_range) {
            if d.is_finite() {
                certified_moved = Some(certified_moved.map_or(d, |prev| prev.min(d)));
            }
        }
    }
    if full_turn {
        if let (Some(old_nurb), Some(new_nurb)) = (
            old_ellipse.base().nurb.as_ref(),
            rebuilt.base().nurb.as_ref(),
        ) {
            if let (Some((d_old, old_sweep, _)), Some((d_new, new_sweep, _))) = (
                ellipse_curve_to_analytic_bound(
                    k,
                    old_nurb,
                    [ivl.min(), ivl.max()],
                    o,
                    x,
                    y,
                    rx,
                    ry,
                )?,
                ellipse_curve_to_analytic_bound(
                    k,
                    new_nurb,
                    [range.min(), range.max()],
                    o,
                    x,
                    y,
                    rx,
                    ry,
                )?,
            ) {
                let abs_old = old_sweep.lo.max(-old_sweep.hi);
                let abs_new = new_sweep.lo.max(-new_sweep.hi);
                if abs_old > std::f64::consts::PI && abs_new > std::f64::consts::PI {
                    let omitted_rad = (Ivl::from(2.0 * std::f64::consts::PI) - Ivl::from(abs_old))
                        .hi
                        .max((Ivl::from(2.0 * std::f64::consts::PI) - Ivl::from(abs_new)).hi)
                        .max(0.0);
                    let ang_gap = (Ivl::from(max_r) * Ivl::from(0.5) * Ivl::from(omitted_rad)).hi;
                    let b_quadric = (Ivl::from(d_old) + Ivl::from(d_new) + Ivl::from(ang_gap)).hi;
                    if b_quadric.is_finite() {
                        certified_moved =
                            Some(certified_moved.map_or(b_quadric, |prev| prev.min(b_quadric)));
                    }
                }
            }
        }
    }
    let Some(certified_moved) = certified_moved else {
        healed.refused_edges.push((e, Refusal::NotEnclosed));
        return Ok(false);
    };
    let moved = next_up(certified_moved.max(seam_snap));
    if !within(moved, tol) {
        healed.refused_edges.push((e, Refusal::PieceTooLong(moved)));
        return Ok(false);
    }

    // Ensure the rebuilt curve passes end/face certificates.
    let cut_gaps = match face_gaps(k, b, e, &new_curve)? {
        Ok(g) => g,
        Err((f, gap)) => {
            healed.refused_edges.push((e, Refusal::CutOffFace(f, gap)));
            return Ok(false);
        }
    };
    for (x_v, at) in [(sv, range.min()), (ev, range.max())] {
        if let Err(d) = end_on_vertex(b, x_v, &new_curve, at)? {
            healed.refused_edges.push((e, Refusal::CutEnd(d)));
            return Ok(false);
        }
    }

    let check_faces = affected_faces(b, &[e], &[])?;
    let _ = &mut rebuilt;
    match try_certified_edit(
        k,
        b,
        env,
        EditCheckScope {
            watched_edges: &[e],
            extra_vertices: &[],
            check_faces: &check_faces,
            check_edges: &[e],
            cut: true,
        },
        |k, b, env| {
            edge::replace_3d_curve(b, e, Some(new_curve), env)?;
            if let Err(why) = try_remake_trims(k, b, e, &cut_gaps, true)? {
                return Ok(Err(why));
            }
            Ok(Ok(()))
        },
    )? {
        Ok(()) => {
            healed.cut_pieces.push((e, moved));
            Ok(true)
        }
        Err(why) => {
            healed.refused_edges.push((e, why));
            Ok(false)
        }
    }
}

/// Cleans 2D UV trim B-splines failing `SmBSplineCurve::Test #15` (measured on their face's
/// surface) or `#3 / #4` (coincident end control points) without growing any edge or vertex
/// tolerance.
fn clean_degenerate_trims(k: &mut Kernel, b: &mut Brep, healed: &mut Healed) -> Result<bool> {
    let mut any = false;
    let mut seen_holders: BTreeSet<EdgeuseId> = BTreeSet::new();
    for e in p1::edges(b, None)? {
        k.check_cancelled(OP)?;
        let edge_tol = edge::tolerance(b, e)?;
        let ends = edge_ends(k, b, e)?;
        for eu in edge::edgeuses(b, e, None, None)? {
            k.check_cancelled(OP)?;
            let (trim_opt, holder_opt) = eu1::uv_trim_curve(b, eu)?;
            let Some(holder) = holder_opt else {
                continue;
            };
            if !seen_holders.insert(holder) {
                continue;
            }
            let Some(trim_curve) = trim_opt else {
                continue;
            };
            let CurveKind::BSpline(orig_trim_ref) = trim_curve.kind() else {
                continue;
            };
            let orig_trim = orig_trim_ref.clone();
            let orig_trim = &orig_trim;
            let Some(f) = eu1::face(b, holder)? else {
                continue;
            };
            let face_rec = b.face(f)?;
            let face_domain = face_rec.uv_domain;
            let Some(surface) = face_rec.surface.clone() else {
                continue;
            };

            let has_pole = orig_trim.trim_has_internal_pole(k, Some(&surface), PIECE_POLE_TOL)?;
            let (bad_s, bad_e) = has_coincident_end_cpts(orig_trim);
            let skip_s = if bad_s {
                let p0 = orig_trim
                    .nurb_ref()?
                    .cpts()
                    .first()
                    .copied()
                    .map(to_euclid)
                    .unwrap_or_default();
                is_zero_speed_tangent_end(
                    orig_trim,
                    0,
                    EFF_ZERO * (1.0 + p0.max_dimension()),
                    Some(&ends),
                )?
            } else {
                false
            };
            let skip_e = if bad_e {
                let pn = orig_trim
                    .nurb_ref()?
                    .cpts()
                    .last()
                    .copied()
                    .map(to_euclid)
                    .unwrap_or_default();
                is_zero_speed_tangent_end(
                    orig_trim,
                    1,
                    EFF_ZERO * (1.0 + pn.max_dimension()),
                    Some(&ends),
                )?
            } else {
                false
            };
            let fix_s = bad_s && !skip_s;
            let fix_e = bad_e && !skip_e;
            if !has_pole && !fix_s && !fix_e {
                continue;
            }

            let dom = surface.natural_uv_domain_with_nurb(k)?;
            let closed_u = surface
                .is_closed(k, &dom, SurfParamType::U, Some(edge_tol), false)?
                .0;
            let closed_v = surface
                .is_closed(k, &dom, SurfParamType::V, Some(edge_tol), false)?
                .0;

            let mut replaced_bound: Option<f64> = None;
            let mut refusal: Option<Refusal> = None;

            // 1. Exact planar trim projection when the face is a plane.
            if let Some(map) = plane_map(k, &surface, &face_domain)? {
                if let Some(trimmed) = edge::create_trimmed_nurbs_curve(k, b, e)? {
                    if let Some(mut planar_c) = planar_trim(&trimmed, &map)? {
                        let orig_ivl = orig_trim.natural_interval();
                        if let CurveKind::BSpline(pbs) = planar_c.kind_mut() {
                            if let Ok(pn) = pbs.get_or_create_gw_nurb() {
                                let _ = pn.reparam_to_interval(NurbsInterval::new(
                                    orig_ivl.min(),
                                    orig_ivl.max(),
                                ));
                            }
                        }
                        if let CurveKind::BSpline(pbs) = planar_c.kind() {
                            if trim_is_clean(
                                k,
                                pbs,
                                &surface,
                                &face_domain,
                                [closed_u, closed_v],
                                [skip_s, skip_e],
                            )? {
                                match face_gaps(k, b, e, &trimmed)? {
                                    Ok(gaps) => {
                                        if let Some((_, g)) = gaps.iter().find(|(gf, _)| *gf == f) {
                                            if install_trim_without_growth(
                                                k, b, e, f, holder, planar_c, *g,
                                            )? {
                                                replaced_bound = Some(*g);
                                            }
                                        }
                                    }
                                    Err((gf, g)) => {
                                        refusal = Some(Refusal::CutOffFace(gf, g));
                                    }
                                }
                            }
                        }
                    }
                }
            }

            // 2. Direct certified 2D B-spline cleanup (cuts/knot removal/end trim + reparam).
            if replaced_bound.is_none() {
                let orig_ivl = orig_trim.natural_interval();
                let (orig_t0, orig_t1) = (orig_ivl.min(), orig_ivl.max());
                let metric = orig_trim.trim_metric_matrix(k, Some(&surface))?;
                if let Some((lu, lv, net_eps)) =
                    surface_uv_lipschitz(k, &surface, &face_domain, &[orig_trim])?
                {
                    let budget_3d = (Ivl::from(GAP_SHARE) * Ivl::from(edge_tol)
                        - Ivl::from(2.0) * Ivl::from(net_eps))
                    .lo;
                    if positive(budget_3d) {
                        let max_l = lu.max(lv).max(1e-12);
                        let uv_budget = budget_3d / (2.0 * max_l);
                        let mut work_bs = orig_trim.clone();
                        let mut uv_moved = 0.0_f64;
                        let mut edited = false;
                        let max_rounds = work_bs.nurb_ref()?.knots().len();
                        for _ in 0..max_rounds {
                            k.check_cancelled(OP)?;
                            let cur_nurb = work_bs.nurb_ref()?.clone();
                            let rational = work_bs.is_rational()?;
                            let step = if let Some(res) =
                                cut_one_piece_in(&cur_nurb, rational, 2, metric)?
                            {
                                Some(res)
                            } else if work_bs.trim_has_internal_pole(
                                k,
                                Some(&surface),
                                PIECE_POLE_TOL,
                            )? {
                                clean_non_c0_internal_pole(
                                    k,
                                    &work_bs,
                                    uv_budget,
                                    2,
                                    metric,
                                    Some(&surface),
                                )?
                            } else {
                                None
                            };
                            let Some((next_c, step_uv)) = step else {
                                break;
                            };
                            let next_uv = next_up(uv_moved + step_uv);
                            if !within(next_uv, uv_budget) {
                                refusal = Some(Refusal::PieceTooLong(next_up(
                                    (Ivl::from(max_l) * Ivl::from(next_uv)
                                        + Ivl::from(2.0) * Ivl::from(net_eps))
                                    .hi,
                                )));
                                break;
                            }
                            if let CurveKind::BSpline(nbs) = next_c.kind() {
                                work_bs = nbs.clone();
                                uv_moved = next_uv;
                                edited = true;
                            } else {
                                break;
                            }
                        }
                        let (now_s, now_e) = has_coincident_end_cpts(&work_bs);
                        if (now_s && !skip_s) || (now_e && !skip_e) {
                            match trim_coincident_end_pair(
                                k,
                                &work_bs,
                                (uv_budget - uv_moved).max(0.0),
                                2,
                                Some(&surface),
                                now_s && !skip_s,
                                now_e && !skip_e,
                            )? {
                                EndTrimOutcome::Trimmed(next_c, step_uv) => {
                                    if let CurveKind::BSpline(nbs) = next_c.kind() {
                                        work_bs = nbs.clone();
                                        edited = true;
                                    }
                                    let _ = step_uv;
                                }
                                EndTrimOutcome::OverBudget(step_uv) => {
                                    refusal = Some(Refusal::PieceTooLong(next_up(
                                        (Ivl::from(max_l) * Ivl::from(uv_moved + step_uv)
                                            + Ivl::from(2.0) * Ivl::from(net_eps))
                                        .hi,
                                    )));
                                }
                                EndTrimOutcome::None => {}
                            }
                        }
                        if edited {
                            let mut reparamed = work_bs.clone();
                            let reparam_ok = reparamed
                                .get_or_create_gw_nurb()
                                .and_then(|rn| {
                                    rn.reparam_to_interval(NurbsInterval::new(orig_t0, orig_t1))
                                })
                                .is_ok()
                                && reparamed.natural_interval() == orig_ivl;
                            if reparam_ok {
                                let enough = CLEANED_ENOUGH * uv_budget;
                                let uv_diff_res: Result<f64> = (|| {
                                    let orig_c = Curve::from(orig_trim.clone());
                                    let rep_c = Curve::from(reparamed.clone());
                                    let mut cuts = vec![orig_t0, orig_t1];
                                    for &u in orig_trim
                                        .nurb_ref()?
                                        .knots()
                                        .iter()
                                        .chain(reparamed.nurb_ref()?.knots().iter())
                                    {
                                        if orig_t0 < u && u < orig_t1 {
                                            cuts.push(u);
                                        }
                                    }
                                    cuts.sort_by(f64::total_cmp);
                                    cuts.dedup();
                                    let mut max_diff = 0.0_f64;
                                    for pair in cuts.windows(2) {
                                        let &[ta, tb] = pair else {
                                            continue;
                                        };
                                        if ta < tb {
                                            // (nor below the largest gap so far: the
                                            // bound is the largest of the pieces')
                                            let d = bounds::curves_within(
                                                &orig_c,
                                                [ta, tb],
                                                &rep_c,
                                                [ta, tb],
                                                enough.max(max_diff),
                                            )?;
                                            max_diff = max_diff.max(d);
                                        }
                                    }
                                    Ok(max_diff)
                                })();
                                if let Ok(uv_diff) = uv_diff_res {
                                    if let Some((lu2, lv2, net_eps2)) = surface_uv_lipschitz(
                                        k,
                                        &surface,
                                        &face_domain,
                                        &[orig_trim, &reparamed],
                                    )? {
                                        let lip = (Ivl::from(lu2) * Ivl::from(lu2)
                                            + Ivl::from(lv2) * Ivl::from(lv2))
                                        .sqrt();
                                        let bound_3d = (lip * Ivl::from(uv_diff)
                                            + Ivl::from(2.0) * Ivl::from(net_eps2))
                                        .hi;
                                        if bound_3d.is_finite()
                                            && within(bound_3d, GAP_SHARE * edge_tol)
                                        {
                                            if trim_is_clean(
                                                k,
                                                &reparamed,
                                                &surface,
                                                &face_domain,
                                                [closed_u, closed_v],
                                                [skip_s, skip_e],
                                            )? && install_trim_without_growth(
                                                k,
                                                b,
                                                e,
                                                f,
                                                holder,
                                                Curve::from(reparamed),
                                                0.0,
                                            )? {
                                                replaced_bound = Some(bound_3d);
                                            }
                                        } else if bound_3d.is_finite() {
                                            refusal = Some(Refusal::PieceTooLong(bound_3d));
                                        }
                                    }
                                }
                            }
                        }
                    } else {
                        refusal = Some(Refusal::PieceTooLong(next_up(2.0 * net_eps)));
                    }
                }
            }

            if let Some(bound) = replaced_bound {
                healed.cut_pieces.push((e, bound));
                any = true;
            } else if !healed.refused_edges.iter().any(|(re, _)| *re == e) {
                healed
                    .refused_edges
                    .push((e, refusal.unwrap_or(Refusal::NotEnclosed)));
            }
        }
    }
    Ok(any)
}

/// Cuts the pieces of no length out of each edge's B-spline or ellipse curve ([`cut_one_piece`])
/// and cleans degenerate 2D UV trims when the certified bound of what the edit moves is within
/// the edge's tolerance, then makes the edge's trims again from the new curve. Run inside an edit.
///
/// # Errors
///
/// Those of the bounds, the curve replacement and the trims' remaking.
pub fn cut_degenerate_pieces(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    healed: &mut Healed,
) -> Result<bool> {
    let mut any = false;
    for e in p1::edges(b, None)? {
        k.check_cancelled(OP)?;
        if matches!(curve_of(b, e)?.kind(), CurveKind::Ellipse(_)) {
            if clean_ellipse_edge(k, b, e, env, healed)? {
                any = true;
            }
            continue;
        }
        let tol = edge::tolerance(b, e)?;
        // each cut removes a piece: at most as many cuts as the curve has knots
        let knots = match curve_of(b, e)?.kind() {
            CurveKind::BSpline(s) => s.nurb_ref()?.knots().len(),
            _ => continue,
        };
        if knots == 0 {
            continue;
        }
        let orig_ends = edge_ends(k, b, e)?;
        let orig_end_pts = match curve_of(b, e)?.kind() {
            CurveKind::BSpline(s) => {
                let pw = s.nurb_ref()?.cpts();
                match (pw.first(), pw.last()) {
                    (Some(&a), Some(&z)) => Some((to_euclid(a), to_euclid(z))),
                    _ => None,
                }
            }
            _ => None,
        };
        let first = match next_certified_cut(k, b, e, tol, 0.0, &orig_ends, orig_end_pts)? {
            Ok(Some(first)) => first,
            Ok(None) => continue,
            Err(why) => {
                healed.refused_edges.push((e, why));
                continue;
            }
        };
        let check_faces = affected_faces(b, &[e], &[])?;
        match try_certified_edit(
            k,
            b,
            env,
            EditCheckScope {
                watched_edges: &[e],
                extra_vertices: &[],
                check_faces: &check_faces,
                check_edges: &[e],
                cut: true,
            },
            |k, b, env| {
                let CertifiedCut {
                    curve: first_c,
                    mut gaps,
                    mut moved,
                } = first;
                edge::replace_3d_curve(b, e, Some(first_c), env)?;
                let mut follow_up_refusal = None;
                for _ in 1..knots {
                    match next_certified_cut(k, b, e, tol, moved, &orig_ends, orig_end_pts)? {
                        Ok(Some(CertifiedCut {
                            curve: c,
                            gaps: cut_gaps,
                            moved: total,
                        })) => {
                            edge::replace_3d_curve(b, e, Some(c), env)?;
                            gaps = cut_gaps;
                            moved = total;
                        }
                        Ok(None) => break,
                        Err(why) => {
                            follow_up_refusal = Some(why);
                            break;
                        }
                    }
                }
                if let Err(why) = try_remake_trims(k, b, e, &gaps, true)? {
                    return Ok(Err(why));
                }
                Ok(Ok((moved, follow_up_refusal)))
            },
        )? {
            Ok((moved, follow_up_refusal)) => {
                healed.cut_pieces.push((e, moved));
                if let Some(why) = follow_up_refusal {
                    healed.refused_edges.push((e, why));
                }
                any = true;
            }
            Err(why) => {
                healed.refused_edges.push((e, why));
            }
        }
    }
    if clean_degenerate_trims(k, b, healed)? {
        any = true;
    }
    Ok(any)
}

/// Both heals, in turn, until neither changes anything: short edges squeezed, then the
/// two-edge faces that leaves collapsed (each collapse can leave another edge short).
/// Finally, tighten over-wide edge and vertex tolerances to certified bounds on the
/// surviving geometry. Run inside an edit.
///
/// # Errors
///
/// As [`collapse_short_edges`] and [`collapse_coincident_two_edge_faces`].
pub fn heal_short_edges_and_slivers(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
) -> Result<Healed> {
    let mut healed = Healed::default();
    cut_degenerate_pieces(k, b, env, &mut healed)?;
    let targets = squeeze_targets(k, b)?;
    let rounds = p1::faces(b, None)?.len().saturating_add(1);
    for _ in 0..rounds {
        let squeezed = collapse_short_edges(k, b, env, &targets, &mut healed)?;
        healed.refused_faces.clear();
        let collapsed = collapse_coincident_two_edge_faces(k, b, env, &mut healed)?;
        let folded_coincident =
            super::coincident_edges::heal_coincident_hairpins(k, b, env, &mut healed)?;
        let folded_partial =
            super::partial_coincidence::heal_partial_coincidence_and_loops(k, b, env, &mut healed)?;
        let folded = folded_coincident || folded_partial;
        if folded {
            healed.refused_faces.retain(|(f, _)| b.face(*f).is_ok());
        }
        if !squeezed && !collapsed && !folded {
            break;
        }
    }
    super::coincident_edges::rebuild_degenerate_trims_on_valid_edges(k, b, env, &mut healed)?;
    let edges = b.edge_list().to_vec();
    let tightened = super::bad_gaps::tighten_wide_tolerances(k, b, edges)?;
    (healed.tightened_edges, healed.tightened_vertices) = (tightened.edges, tightened.vertices);
    healed.tightened_tolerances = tightened.body;
    Ok(healed)
}
