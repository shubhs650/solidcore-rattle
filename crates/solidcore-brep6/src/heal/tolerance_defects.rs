// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::tolerance_defects` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::heal::tolerance_defects::*;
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

pub fn local_check(
    k: &mut Kernel,
    b: &mut Brep,
    faces: &[FaceId],
    edges: &[EdgeId],
) -> Result<Option<LocalCheck>> {
    if b.naming() == NamingScheme::Unknown {
        return Ok(None);
    }
    let live_faces: Vec<FaceId> = faces
        .iter()
        .copied()
        .filter(|&f| b.face(f).is_ok())
        .collect();
    let mut edge_set: BTreeSet<EdgeId> = edges
        .iter()
        .copied()
        .filter(|&e| b.edge(e).is_ok())
        .collect();
    let mut edgeuses = BTreeSet::<EdgeuseId>::new();
    for &f in &live_faces {
        for l in face2::loops(b, f, false, None)? {
            if let Some(lu) = b.loop_(l)?.loopuse {
                for eu in lu1::edgeuses(b, lu, None, None)? {
                    edgeuses.insert(eu);
                    if let Some(e) = eu1::edge(b, eu)? {
                        edge_set.insert(e);
                    }
                }
            }
        }
    }
    let live_edges: Vec<EdgeId> = edge_set.into_iter().collect();
    for &e in &live_edges {
        for &eu in &b.edge(e)?.edgeuses {
            edgeuses.insert(eu);
        }
    }
    let brep = check_brep_local(k, b, CheckLevel::Level2, &live_faces, &live_edges)?;
    let mut domain_bounds_failures = 0usize;
    for &f in &live_faces {
        let face = b.face(f)?;
        if let Some(surface) = face.surface.as_ref() {
            let natural = surface.natural_uv_domain_with_nurb(k)?;
            if !face.uv_domain.is_contained_by(&natural, EFF_ZERO) {
                domain_bounds_failures += 1;
            }
        }
    }
    let mut trim_domain_failures = [0usize; 3];
    for eu in edgeuses {
        if let Some(trim) = eu1::uv_trim_curve(b, eu)?.0 {
            let (Some(f), Some(e)) = (eu1::face(b, eu)?, eu1::edge(b, eu)?) else {
                continue;
            };
            let domain = b.face(f)?.uv_domain;
            let ivl = b.edge(e)?.interval;
            let mut point = Vec3::UNDEF;
            for (slot, t) in [
                (0, ivl.min()),
                (1, ivl.max()),
                (2, (ivl.min() + ivl.max()) / 2.0),
            ] {
                match trim.evaluate_point(k, t) {
                    Ok(p) => point = p,
                    Err(err) if is_fatal_error(&err) => return Err(err),
                    Err(_) => {}
                }
                if !domain.contains_point(Point2::new(point.x, point.y), 0.0001) {
                    if let Some(count) = trim_domain_failures.get_mut(slot) {
                        *count += 1;
                    }
                }
            }
        }
    }
    Ok(Some(LocalCheck {
        brep,
        trim_domain_failures,
        domain_bounds_failures,
    }))
}

/// Runs `edit` inside a `Brep::with_rollback` transaction, also rolling back `env`'s records and
/// attributes on refusal or soft error, and rejecting any edit that grows a watched tolerance or
/// introduces a new local SMLib check failure on the surviving affected faces and edges.
pub fn try_certified_edit<T>(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    scope: EditCheckScope<'_>,
    edit: impl FnOnce(
        &mut Kernel,
        &mut Brep,
        &mut NotifyEnv<'_>,
    ) -> Result<std::result::Result<T, Refusal>>,
) -> Result<std::result::Result<T, Refusal>> {
    let tols = snapshot_tolerances(b, scope.watched_edges, scope.extra_vertices)?;
    let saved_records = env.records.clone();
    let saved_attributes = env.attributes.clone();
    let out = b.with_rollback(
        |b| {
            let before = local_check(k, b, scope.check_faces, scope.check_edges)?;
            let res = match edit(k, b, env)? {
                Ok(v) => v,
                Err(why) => return Ok(Err(why)),
            };
            let mut rebind_edges = scope.check_edges.to_vec();
            rebind_edges.extend(face_incident_edges(b, scope.check_faces)?);
            rebind_affected_edges(b, env, &rebind_edges)?;
            if tolerances_grew(b, &tols) {
                return Ok(Err(Refusal::TrimWouldGrow { cut: scope.cut }));
            }
            let after = match local_check(k, b, scope.check_faces, scope.check_edges) {
                Ok(c) => c,
                Err(e) if is_fatal_error(&e) => return Err(e),
                Err(_) => return Ok(Err(Refusal::CheckRegressed { cut: scope.cut })),
            };
            let regressed = match (before.as_ref(), after.as_ref()) {
                (Some(before), Some(after)) => after.regressed_from(before),
                _ => false,
            };
            if regressed {
                return Ok(Err(Refusal::CheckRegressed { cut: scope.cut }));
            }
            Ok(Ok(res))
        },
        |r| matches!(r, Ok(Ok(_))),
    );
    if !matches!(out, Ok(Ok(_))) {
        *env.records = saved_records;
        *env.attributes = saved_attributes;
    }
    out
}

pub fn collapse_short_edge_with_defer(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    e: EdgeId,
    target: Option<Point3>,
    defer_two_edge_faces: bool,
) -> Result<std::result::Result<Squeezed, Refusal>> {
    let Some((v, w)) = ends(b, e)? else {
        return Ok(Err(Refusal::Closed));
    };
    let (pv, pw) = (vertex::point(b, v)?, vertex::point(b, w)?);
    let p = target.unwrap_or_else(|| midpoint(pv, pw));
    collapse_short_edge_into(k, b, env, e, v, w, p, defer_two_edge_faces)
}

pub fn collapse_short_edge_into(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    e: EdgeId,
    survivor: VertexId,
    removed: VertexId,
    p: Point3,
    defer_two_edge_faces: bool,
) -> Result<std::result::Result<Squeezed, Refusal>> {
    let bound = match short_edge_bound(b, e, Some(p))? {
        Ok(found) => found,
        Err(why) => return Ok(Err(why)),
    };
    if !within(bound, edge::tolerance(b, e)?) {
        return Ok(Err(Refusal::TooLong(bound)));
    }
    let ps = vertex::point(b, survivor)?;
    let survivor_unmoved = ps == p;
    let neighbours = match certified_neighbours(k, b, e, survivor, removed, p)? {
        Ok(n) => n,
        Err(why) => return Ok(Err(why)),
    };
    let surviving_edges: Vec<EdgeId> = neighbours.iter().map(|(n, ..)| *n).collect();
    let mut watched_edges = Vec::new();
    watched_edges.push(e);
    watched_edges.extend_from_slice(&surviving_edges);
    let mut check_faces = affected_faces(b, &watched_edges, &[survivor, removed])?;
    if defer_two_edge_faces {
        let mut deferred = Vec::new();
        for &f in &check_faces {
            if becomes_two_edge_face(b, e, f)? {
                deferred.push(f);
            }
        }
        if !deferred.is_empty() {
            check_faces.retain(|f| !deferred.contains(f));
        }
    }
    let moved = bounds::points(ps, p)?;
    try_certified_edit(
        k,
        b,
        env,
        EditCheckScope {
            watched_edges: &watched_edges,
            extra_vertices: &[survivor, removed],
            check_faces: &check_faces,
            check_edges: &surviving_edges,
            cut: false,
        },
        |k, b, env| {
            crate::topology::brep::p3::squeeze_edge(k, b, env, e, survivor)?;
            if !survivor_unmoved {
                let vref = (env.key_of)(EntityRef::Vertex(survivor));
                let uref = |vu: VertexuseId| (env.key_of)(EntityRef::Vertexuse(vu));
                vertex::set_point(
                    b,
                    survivor,
                    p,
                    &mut *env.records,
                    &mut *env.attributes,
                    env.context.as_deref_mut(),
                    vref,
                    &uref,
                )?;
            }
            reset_vertex_gap_caches(b, survivor)?;
            let mut re_ended = Vec::new();
            for (n, c, gaps) in neighbours {
                edge::replace_3d_curve(b, n, Some(c), env)?;
                if let Err(why) = try_remake_trims(k, b, n, &gaps, false)? {
                    return Ok(Err(why));
                }
                re_ended.push((n, gaps.iter().map(|(_, g)| *g).fold(0.0, f64::max)));
            }
            Ok(Ok(Squeezed {
                edge: e,
                survivor,
                removed,
                bound,
                moved,
                re_ended,
            }))
        },
    )
}
