// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology::end_smooth` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{defect, missing_defect, need, new_corner_vertex, radial, NO_SOLVER_OF_BLENDED_EU};
use crate::blend::fillet_geom::p1::FilStatus;
use crate::blend::fillet_geom::p1::FilletBrep;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_geom::p1::FilletVertex;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{det, Point2, Point3, Vec2, Vec3};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::api_queries::edge_closest_point;
use crate::surface::plane::Plane;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2::binormal_ignoring_status;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

pub const OP: &str = "blend::fillet_corner::topology::end_smooth";

/// The geometry of the round at its End: the blended edge, the round's faces, its radius, the
/// angle at which a face's end is a crease and the corner's tangency tolerance.
#[derive(Debug, Clone, Copy)]
pub struct EndAt {
    pub vertex: VertexId,
    pub fil_eu: EdgeuseId,
    pub blended: EdgeId,
    pub faces: [FaceId; 2],
    /// The blended edge's unit tangent at the vertex, as its curve runs.
    pub tangent: Vec3,
    /// The unit direction from the vertex along the blended edge, onto the round.
    pub onto: Vec3,
    pub radius: f64,
    pub crease_rad: f64,
    /// The corner's 3D tolerance.
    pub tol_3d: f64,
    /// The cosine of the corner's tangency tolerance: an edge leaving the vertex within it of
    /// the blended edge's line is tangent to it there.
    pub tangent_cos: f64,
}

/// Not the fork's (tangency-labs/solidcraft#15437): the End's cap at a smooth vertex, the plane
/// through the vertex where the round ends. The round ends where its first rail reaches the end
/// of the face it rolls on (the minimal trim: the blend trimmed at the first boundary of a face
/// it touches); the fork's cap is square to the edge, which is that rule where no face ends
/// across it. A face of the round ends at the vertex in an edge other than the blended edge; that
/// end bounds the cap only when it leaves the vertex across the blended edge's line (an edge
/// within the corner's tangency tolerance of that line is one the round runs on into, or the end
/// of a face that closes to a cusp there, which no rail reaches), when it is a crease (its faces meeting at more than `crease_rad`: a tangent end is rolled over, as
/// in tangency-labs/solidcore#2406) and leans over the round (it makes an acute angle with the
/// blended edge), so the square plane would cross it and end the rail on the face beyond, which
/// the round does not touch. The cap then holds the face's end: the plane through the vertex
/// and the point where the rail meets that end (the end met at the rail's distance from the
/// blended edge, `radius tan(turn / 2)` for the faces' turn at the vertex), the one closest to
/// square to the edge; two such ends, the plane through both. The cap's trace on each face then
/// runs from the vertex into that face: on a face that ends there, along its end; on one that runs
/// on past the vertex, between the blended edge and the edge the round runs on into, nearly in
/// line with it (so a rail that ends a little past the vertex still ends on its face).
///
/// # Errors
/// Those of the edge and face queries, the evaluations and the unitizations.
pub fn end_cap(k: &Kernel, target: &mut Brep, at: &EndAt) -> Result<Vec3> {
    let origin = vertex::point(target, at.vertex)?;
    let ivl = edge::interval(target, at.blended)?;
    let t = if edge::start_vertex(target, at.blended)? == Some(at.vertex) {
        ivl.min()
    } else {
        ivl.max()
    };
    // the faces' normals at the vertex, and their turn across the edge
    let n0 = binormal_ignoring_status(k, target, at.fil_eu, t, false)?
        .face_normal
        .unitize()?;
    let n1 = binormal_ignoring_status(k, target, radial(target, at.fil_eu)?, t, false)?
        .face_normal
        .unitize()?;
    let turn = n0.angle_between(n1)?;
    // the rails' distance from the blended edge at the vertex
    let reach = at.radius * det::tan(turn / 2.0);

    let mut held: Vec<Vec3> = Vec::new();
    for face in at.faces {
        for e in vertex::edges(target, at.vertex, Some(face))? {
            if e == at.blended || !is_crease_at(k, target, at.vertex, e, at.crease_rad)? {
                continue;
            }
            let Some(curve) = edge::curve(target, e)? else {
                continue;
            };
            let ivl = edge::interval(target, e)?;
            let from_start = edge::start_vertex(target, e)? == Some(at.vertex);
            let pv = curve.evaluate(
                k,
                if from_start { ivl.min() } else { ivl.max() },
                1,
                true,
                true,
            )?;
            let Some(&d) = pv.get(1) else { continue };
            let d = if from_start { d } else { -d }.unitize()?;
            let lean = d.dot(at.onto);
            if lean.abs() >= at.tangent_cos {
                // tangent to the blended edge's line: the edge the round runs on into, or a
                // face's end closing to a cusp, which no rail reaches
                continue;
            }
            if lean <= 0.0 || reach * lean <= at.tol_3d * (1.0 - lean * lean).sqrt() {
                // the square plane's trace stays on the face: this end does not bound the cap.
                // Not the fork's (tangency-labs/solidcraft#17715): nor does an end that leans
                // over the round so little that the plane holding it meets the end at the
                // rail's distance within the corner's 3D tolerance of the square plane
                // (`reach lean / sqrt(1 - lean^2)`, the rail `reach` from the edge): a ring's
                // rim circle where the blended edge, its meridian arc, ends, square to it and
                // leaning only by its tangent's rounding
                continue;
            }
            // where the rail meets the face's end: the end at the rail's distance from the edge
            let along = reach / (1.0 - lean * lean).sqrt();
            let met = edge_closest_point(k, target, e, origin + d * along)?;
            let dir = (met.closest.point - origin).unitize().unwrap_or(d);
            if !held.iter().any(|h| h.cross(dir).length() <= 1e-12) {
                held.push(dir);
            }
        }
    }
    let through = match held.as_slice() {
        [] => return Ok(at.tangent),
        [d] => at.tangent - *d * at.tangent.dot(*d),
        [d0, d1, ..] => {
            let both = d0.cross(*d1);
            if both.length() <= 1e-12 {
                at.tangent - *d0 * at.tangent.dot(*d0)
            } else {
                both
            }
        }
    };
    let mut n = through.unitize()?;
    if n.dot(at.tangent) < 0.0 {
        n = -n;
    }
    Ok(n)
}

/// Whether edge `e`'s two faces meet at `vertex` at an angle over `angle_rad`: each edge use's
/// binormal there is off square to the other face's normal by more than it. A lamina or
/// non-manifold edge is no crease.
///
/// # Errors
/// Those of the edge queries and the binormal evaluations.
fn is_crease_at(
    k: &Kernel,
    target: &mut Brep,
    vertex: VertexId,
    e: EdgeId,
    angle_rad: f64,
) -> Result<bool> {
    if !edge::is_manifold(target, e)? {
        return Ok(false);
    }
    let ivl = edge::interval(target, e)?;
    let at = if edge::start_vertex(target, e)? == Some(vertex) {
        ivl.min()
    } else {
        ivl.max()
    };
    let Some(eu0) = edge::primary_edgeuse(target, e)? else {
        return Ok(false);
    };
    let Some(eu_other) = eu1::radial(target, eu0)? else {
        return Ok(false);
    };
    let r0 = binormal_ignoring_status(k, target, eu0, at, false)?;
    let r1 = binormal_ignoring_status(k, target, eu_other, at, false)?;
    let (Ok(n0), Ok(n1), Ok(b0), Ok(b1)) = (
        r0.face_normal.unitize(),
        r1.face_normal.unitize(),
        r0.binormal.unitize(),
        r1.binormal.unitize(),
    ) else {
        return Ok(false);
    };
    if n0.dot(n1) < 0.0 {
        return Ok(true);
    }
    let off = b1.dot(n0).abs().max(b0.dot(n1).abs());
    Ok(det::asin(off) > angle_rad)
}

/// Why a blended edge use at a smooth vertex without a face is the kernel's fault.
pub const NO_BLEND_FACE: &str = "the blended edge use or its radial has no face, though the blend's \
     solver was set up on the faces of both";

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepEdgeHit;

impl SolutionObject for StepEdgeHit {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Other
    }
}

pub struct StepWallCrossing {
    pub cap_edge_index: usize,
    pub side_cap_edge: EdgeId,
    pub step_face: FaceId,
    pub e_wall: EdgeId,
    pub wall_face: FaceId,
    pub wall_b_spline: Curve,
    pub t_rib_cross: f64,
    pub t_wall_cross: f64,
    pub t_wall_corner: f64,
    pub p_cross: Point3,
}

pub fn plane_normal_at(k: &Kernel, surface: &Surface, point: Point3) -> Result<Vec3> {
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let foot = surface.drop_point::<NoObject>(k, point, &domain, &DropPointOptions::default())?;
    surface
        .evaluate_normal(k, foot.result_uv, Side::Left, Side::Left)?
        .unitize()
}

#[allow(clippy::too_many_arguments)]
pub fn find_step_wall_crossing(
    k: &Kernel,
    target: &Brep,
    pseudo: &FilletBrep,
    side_cap_edges: [EdgeId; 2],
    corner_vertex: VertexId,
    origin: Point3,
    cap_normal: &Vec3,
    rib_curve: &Curve,
    rib_ivl: &Extent1d,
    rib_endpoints: [Point3; 2],
    tol_3d: f64,
    ang_tol_cos: f64,
) -> Result<Option<StepWallCrossing>> {
    for (offset, side_cap_edge) in side_cap_edges.into_iter().enumerate() {
        let cap_edge_index = offset + 1;
        let fe = pseudo.fillet_edge(side_cap_edge)?;
        if fe.fillet_edge_type() != FilletEdgeType::OnEdge {
            continue;
        }
        let (Some(e_side), Some(face_side)) = (fe.original_edge(), fe.original_face()) else {
            continue;
        };
        let side_faces = edge::faces(target, e_side, None)?;
        let [f0, f1] = side_faces.as_slice() else {
            continue;
        };
        let step_face = if *f0 == face_side {
            *f1
        } else if *f1 == face_side {
            *f0
        } else {
            continue;
        };
        let Some(step_surf) = crate::topology::face::p2::surface(target, step_face)? else {
            continue;
        };
        if !step_surf.is_planar(k, tol_3d)?.is_planar {
            continue;
        }
        let step_domain = step_surf.natural_uv_domain_with_nurb(k)?;
        let step_foot = step_surf.drop_point::<NoObject>(
            k,
            origin,
            &step_domain,
            &DropPointOptions::default(),
        )?;
        if !step_foot.success || step_foot.gap > tol_3d {
            continue;
        }
        let Ok(step_normal) = step_surf
            .evaluate_normal(k, step_foot.result_uv, Side::Left, Side::Left)?
            .unitize()
        else {
            continue;
        };
        if step_normal.dot(*cap_normal).abs() < ang_tol_cos {
            continue;
        }
        for e_wall in vertex::edges(target, corner_vertex, Some(step_face))? {
            if e_wall == e_side {
                continue;
            }
            let wall_faces = edge::faces(target, e_wall, None)?;
            let [wf0, wf1] = wall_faces.as_slice() else {
                continue;
            };
            let wall_face = if *wf0 == step_face {
                *wf1
            } else if *wf1 == step_face {
                *wf0
            } else {
                continue;
            };
            let Some(orig_wall_curve) = target.edge(e_wall)?.curve.as_ref() else {
                continue;
            };
            let wall_b_spline = orig_wall_curve.copy(k)?;
            if !wall_b_spline.is_kind_of(BSPLINE_CURVE_TYPE) {
                continue;
            }
            let wall_ivl = edge::interval(target, e_wall)?;
            let t_wall_corner = if edge::start_vertex(target, e_wall)? == Some(corner_vertex) {
                wall_ivl.min()
            } else if edge::end_vertex(target, e_wall)? == Some(corner_vertex) {
                wall_ivl.max()
            } else {
                continue;
            };
            let solutions = rib_curve.global_curve_intersect::<StepEdgeHit>(
                k,
                rib_ivl,
                &wall_b_spline,
                &wall_ivl,
                tol_3d,
                &CurveIntersectOptions::default(),
            )?;
            for sol in solutions.as_slice() {
                let t_rib = sol.start.param(0)?;
                let t_wall = sol.start.param(1)?;
                let p_rib = rib_curve.evaluate_point(k, t_rib)?;
                let p_wall = wall_b_spline.evaluate_point(k, t_wall)?;
                if p_rib.distance(p_wall) > tol_3d {
                    continue;
                }
                if p_rib.distance(rib_endpoints[0]) <= tol_3d
                    || p_rib.distance(rib_endpoints[1]) <= tol_3d
                    || p_rib.distance(origin) <= tol_3d
                {
                    continue;
                }
                return Ok(Some(StepWallCrossing {
                    cap_edge_index,
                    side_cap_edge,
                    step_face,
                    e_wall,
                    wall_face,
                    wall_b_spline,
                    t_rib_cross: t_rib,
                    t_wall_cross: t_wall,
                    t_wall_corner,
                    p_cross: p_rib,
                }));
            }
        }
    }
    Ok(None)
}

pub fn split_rib_uv_curve(
    k: &Kernel,
    uv: &Curve,
    fillet_surface: &Surface,
    p_cross: Point3,
    rib_start_pt: Point3,
    rib_end_pt: Point3,
    tol_3d: f64,
) -> Result<(Option<Curve>, Option<Curve>)> {
    let fs_domain = fillet_surface.natural_uv_domain_with_nurb(k)?;
    let foot = fillet_surface.drop_point::<NoObject>(
        k,
        p_cross,
        &fs_domain,
        &DropPointOptions::default(),
    )?;
    if !foot.success || foot.gap > tol_3d * 10.0 {
        return Ok((None, None));
    }
    let uv_ivl = uv.natural_interval();
    let uv_target = Point3::new(foot.result_uv.x, foot.result_uv.y, 0.0);
    let dropped = uv.drop_point(
        k,
        &uv_ivl,
        uv_target,
        None,
        crate::math::BIG_DOUBLE,
        None,
        SolverOperation::Minimize,
    )?;
    if !dropped.success || dropped.parameter <= uv_ivl.min() || dropped.parameter >= uv_ivl.max() {
        return Ok((None, None));
    }
    let uv_min = uv.evaluate_point(k, uv_ivl.min())?;
    let p_uv_min = fillet_surface.evaluate_point(k, Point2::new(uv_min.x, uv_min.y))?;
    let same_dir = p_uv_min.distance(rib_start_pt) <= p_uv_min.distance(rib_end_pt);
    let mut head = uv.copy(k)?;
    let mut head_ivl = Extent1d::from_min_max(uv_ivl.min(), dropped.parameter);
    head.trim(k, &mut head_ivl, TrimMode::Notify)?;
    let mut tail = uv.copy(k)?;
    let mut tail_ivl = Extent1d::from_min_max(dropped.parameter, uv_ivl.max());
    tail.trim(k, &mut tail_ivl, TrimMode::Notify)?;
    if same_dir {
        Ok((Some(head), Some(tail)))
    } else {
        Ok((Some(tail), Some(head)))
    }
}

#[allow(clippy::too_many_arguments)]
pub fn build_split_rib_edge(
    _k: &Kernel,
    pseudo: &mut FilletBrep,
    corner: FilletCornerId,
    geom_id: crate::blend::fillet_geom::p1::FilletGeomId,
    verts: (VertexId, VertexId),
    curve: Curve,
    uv_curve: Option<Curve>,
    orig_face: Option<FaceId>,
) -> Result<EdgeId> {
    let e = pseudo.make_fillet_edge(Some(verts.0), Some(verts.1), Some(corner))?;
    {
        let fe = pseudo.fillet_edge_mut(e)?;
        fe.set_fillet_edge_type(FilletEdgeType::FilletXSideFace);
        fe.set_original_face(orig_face);
        fe.set_status(FilStatus::Processed);
    }
    let prim = need(
        eu1::primary_edgeuse(pseudo.brep(), e)?,
        "split end rib without primary edge use",
    )?;
    pseudo.set_edgeuse_fillet_geom(prim, Some(geom_id))?;
    let ivl = curve.natural_interval();
    set_edge_curve(pseudo.brep_mut(), e, Some(curve))?;
    pseudo.set_uv(prim, uv_curve)?;
    edge::set_interval(pseudo.brep_mut(), e, &ivl)?;
    pseudo.geom_mut(geom_id)?.add_side_fillet_edgeuse(prim);
    Ok(e)
}

/// The plane through `origin` square to `normal`, as a cap of the round between `faces`:
/// its extent past every point of the side faces from `origin` (the blend lies between
/// them), with its NURB made, as `MakeEndAtSmoothVertex` sizes its cap.
///
/// # Errors
/// Those of the unitizations, the tight boxes and the plane's NURB.
pub fn cap_plane_through(
    k: &Kernel,
    target: &mut Brep,
    faces: [FaceId; 2],
    origin: Point3,
    normal: Vec3,
) -> Result<Surface> {
    let mut x = if normal.x.abs() < 0.9 {
        Vec3::new(1.0, 0.0, 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    x = x - normal * x.dot(normal);
    x = x.unitize()?;
    let y = normal.cross(x).unitize()?;
    let mut reach: f64 = 0.0;
    for &f in &faces {
        let bbox = crate::query::face::p3::calculate_tight_bounding_box(k, &mut *target, f)?;
        reach = reach.max(bbox.min().distance(origin));
        reach = reach.max(bbox.max().distance(origin));
    }
    reach *= 2.0;
    let uv_domain = Extent2d::from_bounds(-reach, -reach, 2.0 * reach, 2.0 * reach);
    let mut plane = Plane::new(origin, x, y, Vec2::new(1.0, 1.0), &uv_domain);
    plane.make_nurb()?;
    Ok(Surface::from(plane))
}
