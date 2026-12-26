// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::tight_corner` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::blend_corner::tight_corner::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;
pub(crate) use crate::blend::blend_corner::tight_spec::TightCornerSpec;
use crate::blend::blend_corner::tight_spec::ORTHO_TOL;
use crate::blend::blend_corner::{BlendCorner, BlendCornerEvent, BlendEnd, BlendTurn};
use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::blend::fillet_geom::p1::{
    FilStatus, FilletBrep, FilletEdgeType, FilletSolverId, FilletVertexType,
};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::FilletSurfaceGenerator;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::global_solver::SolverOperation;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
#[cfg(feature = "test-support")]
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
#[cfg(feature = "test-support")]
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, VertexId};

pub const OP_BRIDGE: &str = "blend::blend_corner::tight_corner";

/// Active tight-corner corner bridge detected during corner classification: links a tight
/// same-convexity vertical cylinder solver (`bridge_solver`, radius `r < R`) to its two flanking
/// planar-wall round solvers (`flank_solvers`, radius `R`) across their shared `base_face`, with
/// geometric room proved on `base_face`, both flanking edges, both vertical seam edges, and the
/// corner cylinder.
#[derive(Debug, Clone)]
pub struct TightCornerBridge {
    /// Exact corner geometry (`wall_normals[0]` at `vertices[0]`, `wall_normals[1]` at `vertices[1]`).
    pub spec: TightCornerSpec,
    /// Solver on the tight vertical cylinder / base arc edge.
    pub bridge_solver: FilletSolverId,
    /// Flanking straight-edge solvers `[s_0, s_1]` at `[vertices[0], vertices[1]]`.
    pub flank_solvers: [FilletSolverId; 2],
    /// Target vertices `[v_start, v_end]` of the tight cylinder arc edge.
    pub vertices: [VertexId; 2],
    /// Flanking straight edges `[fe_0, fe_1]` in `target`.
    pub flank_edges: [EdgeId; 2],
    /// Exact straight lengths of `flank_edges` (for cross-bridge room checks on shared edges).
    pub flank_edge_lengths: [f64; 2],
    /// Shared base plane face in `target`.
    pub base_face: FaceId,
    /// Vertical corner cylinder face in `target`.
    pub cyl_face: FaceId,
    /// Flanking planar wall faces `[f_wall_0, f_wall_1]` in `target`.
    pub wall_faces: [FaceId; 2],
    /// Whether rail 0 of `bridge_solver` rolls on `base_face` (else rail 1).
    pub base_is_rail0: bool,
    /// For each flanking solver, whether rail 0 rolls on `base_face` (else rail 1).
    pub flank_base_is_rail0: [bool; 2],
    /// Construction tolerance (`approx_tol_3d`).
    pub tol: f64,
    /// Whether the three solvers are chamfers (#12127): the corner is then the chord surface
    /// of the round's patch, the cone from the arc on `Cr` to `P`
    /// ([`TightCornerSpec::chord_patch_for_rails`]), and its seams the straight `U_i -> P`.
    pub chord: bool,
}

/// Per-corner state carried on each of the two [`BlendCornerEvent::TightCornerJoin`] corners
/// flanking a [`TightCornerBridge`].
#[derive(Debug, Clone)]
pub struct TightCornerJoin {
    /// Shared tight-corner bridge geometry.
    pub bridge: Arc<TightCornerBridge>,
    /// Which end of the tight cylinder arc this Join sits on (`0` = `vertices[0]`, `1` = `vertices[1]`).
    pub side: usize,
}

impl TightCornerBridge {
    /// Returns [`Self::spec`] oriented so `u = 0` matches `pseudo`'s cylinder rail start vertex.
    #[must_use]
    pub fn oriented_spec(&self, u_reversed: bool) -> TightCornerSpec {
        if !u_reversed {
            return self.spec;
        }
        let [n0, n1] = self.spec.wall_normals;
        TightCornerSpec {
            wall_normals: [n1, n0],
            ..self.spec
        }
    }

    /// Returns [`Self::wall_faces`] oriented so index `0` matches `u = 0` and index `1` matches
    /// `u = 1` on `pseudo`'s cylinder rail.
    #[must_use]
    pub const fn oriented_wall_faces(&self, u_reversed: bool) -> [FaceId; 2] {
        let [w0, w1] = self.wall_faces;
        if u_reversed {
            [w1, w0]
        } else {
            [w0, w1]
        }
    }
}

/// Drops `point` onto `surface`, projecting analytically onto infinite planes so an apex or
/// wall contact outside a trimmed face still yields an exact UV for downstream overflow checks.
pub fn drop_on_surface(k: &Kernel, surface: &Surface, point: Point3) -> Result<Option<Point2>> {
    if let SurfaceKind::Plane(plane) = surface.kind() {
        return Ok(Some(plane.project_point_to_uv_domain(point)));
    }
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let dropped =
        surface.drop_point::<NoObject>(k, point, &domain, &DropPointOptions::default())?;
    Ok(dropped.success.then_some(dropped.result_uv))
}

/// Classifies `base` as a [`BlendQuadric`] near `point`, returning `Ok(None)` when the surface
/// is not a clean natural quadric (propagating cancellation / unported errors).
pub fn classify_base_quadric(
    k: &Kernel,
    base: &Surface,
    point: Point3,
    tol: f64,
) -> Result<Option<BlendQuadric>> {
    let Some(uv) = drop_on_surface(k, base, point)? else {
        return Ok(None);
    };
    match BlendQuadric::from_surface(k, base, uv, tol) {
        Ok(q) if q.kind != QuadricKind::None => Ok(Some(q)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Ok(_) | Err(_) => Ok(None),
    }
}

/// Returns the unique edge at `v` shared by `face_a` and `face_b` (the vertical tangent seam
/// between a flanking wall plane and the vertical corner cylinder), or `None` if zero or more
/// than one such edge exists.
pub fn find_single_seam_edge(
    target: &Brep,
    v: VertexId,
    face_a: FaceId,
    face_b: FaceId,
) -> Result<Option<EdgeId>> {
    let mut found = None;
    for e in vertex::edges(target, v, None)? {
        let Some(prim) = eu1::primary_edgeuse(target, e)? else {
            continue;
        };
        let Some(rad) = eu1::radial(target, prim)? else {
            continue;
        };
        if let (Some(fa), Some(fb)) = (eu1::face(target, prim)?, eu1::face(target, rad)?) {
            if (fa == face_a && fb == face_b) || (fa == face_b && fb == face_a) {
                if found.is_some() {
                    return Ok(None);
                }
                found = Some(e);
            }
        }
    }
    Ok(found)
}

/// Whether `edge_id` is a straight line segment on its own parameter interval (works both
/// before and after `create_smooth_edge_sequence` replaces the curve with a joined chain),
/// returning its chord length when straight.
pub fn straight_edge_length(
    k: &Kernel,
    target: &Brep,
    edge_id: EdgeId,
    tol: f64,
) -> Result<Option<f64>> {
    let Some(curve) = edge::curve(target, edge_id)? else {
        return Ok(None);
    };
    let ivl = edge::interval(target, edge_id)?;
    let p0 = curve.evaluate_point(k, ivl.min())?;
    let p1 = curve.evaluate_point(k, ivl.max())?;
    let chord = p1 - p0;
    let len = chord.length();
    if len <= tol {
        return Ok(None);
    }
    let dir = chord * (1.0 / len);
    for frac in [0.125, 0.25, 0.5, 0.75, 0.875] {
        let p = curve.evaluate_point(k, ivl.evaluate(frac))?;
        let rel = p - p0;
        let perp = rel - dir * rel.dot(dir);
        if perp.length() > tol {
            return Ok(None);
        }
    }
    Ok(Some(len))
}

/// Whether `point` classifies inside `face`'s trimmed domain (`strictly_inside` requires
/// `PointClassType::Face`, excluding boundary edges/vertices; otherwise any non-`Unknown` hit
/// accepts contacts lying on a trim edge such as `U_i` on the vertical tangent seam).
pub fn contact_in_face(
    k: &Kernel,
    target: &mut Brep,
    face: FaceId,
    point: Point3,
    strictly_inside: bool,
) -> Result<bool> {
    let zone = face2::tolerance(target, face)?;
    let mut class = PointClassification::new(zone);
    point_3d_classify(
        k,
        target,
        face,
        point,
        zone,
        true,
        &mut class,
        Point3dClassifyOptions::default(),
    )?;
    Ok(if strictly_inside {
        class.point_class() == PointClassType::Face
    } else {
        class.point_class() != PointClassType::Unknown
    })
}

/// Unit tangent direction of `edge_id` leaving vertex `v` into the interior of the edge.
pub fn edge_tangent_leaving(
    k: &Kernel,
    target: &Brep,
    edge_id: EdgeId,
    v: VertexId,
) -> Result<Option<Vec3>> {
    let Some(curve) = edge::curve(target, edge_id)? else {
        return Ok(None);
    };
    let ivl = edge::interval(target, edge_id)?;
    let (start_v, end_v) = edge::start_end_vertices(target, edge_id)?;
    let (param, sign) = if start_v == Some(v) {
        (ivl.min(), 1.0)
    } else if end_v == Some(v) {
        (ivl.max(), -1.0)
    } else {
        return Ok(None);
    };
    let pv = curve.evaluate(k, param, 1, true, true)?;
    let Some(&deriv) = pv.get(1) else {
        return Ok(None);
    };
    if deriv.length() <= EFF_ZERO {
        return Ok(None);
    }
    Ok(Some((deriv * sign).unitize()?))
}

/// Strict dihedral convexity of a manifold edge bounding solid material.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeConvexity {
    /// Material wedge spans more than a half turn (e.g. pocket floor).
    Concave,
    /// Material wedge spans less than a half turn (e.g. box top perimeter).
    Convex,
}

/// Read-only convexity classification on `edge_id` at its midpoint: returns `Some(Concave)`
/// or `Some(Convex)` for a manifold edge bounding solid material with a non-tangent dihedral
/// angle, or `None` for a sheet/wire/tangent edge, without modifying `target`.
pub fn edge_convexity_readonly(
    k: &Kernel,
    target: &Brep,
    edge_id: EdgeId,
) -> Result<Option<EdgeConvexity>> {
    let mut mat_eu = None;
    for u in edge::edgeuses(target, edge_id, None, None)? {
        if !eu1::is_loop_edgeuse(target, u)? {
            continue;
        }
        let Some(shell) = eu1::shell(target, u)? else {
            continue;
        };
        let Some(region) = crate::topology::shell::shell_region(target, shell)? else {
            continue;
        };
        if target.region(region)?.is_void() != 0 {
            continue;
        }
        mat_eu = Some(u);
        break;
    }
    let Some(eu) = mat_eu else {
        return Ok(None);
    };
    let Some(rad) = eu1::radial(target, eu)? else {
        return Ok(None);
    };
    let Some(curve) = edge::curve(target, edge_id)? else {
        return Ok(None);
    };
    let ivl = edge::interval(target, edge_id)?;
    let pv = curve.evaluate(k, ivl.evaluate(0.5), 1, true, true)?;
    let (Some(&pt), Some(&raw_tan)) = (pv.first(), pv.get(1)) else {
        return Ok(None);
    };
    if raw_tan.length() <= EFF_ZERO {
        return Ok(None);
    }

    let eval_side = |u: crate::topology::EdgeuseId| -> Result<Option<(Vec3, Vec3)>> {
        let Some(f) = eu1::face(target, u)? else {
            return Ok(None);
        };
        let Some(fu) = eu1::faceuse(target, u)? else {
            return Ok(None);
        };
        let Some(surf) = face2::surface(target, f)? else {
            return Ok(None);
        };
        let Some(uv) = drop_on_surface(k, surf, pt)? else {
            return Ok(None);
        };
        let mut normal = surf.evaluate_normal(k, uv, Side::Left, Side::Left)?;
        if target.faceuse(fu)?.orientation == OrientType::Opposite {
            normal = -normal;
        }
        let tan = if eu1::orientation(target, u)? == OrientType::Opposite {
            -raw_tan
        } else {
            raw_tan
        };
        let binormal = normal.cross(tan);
        if normal.length() <= EFF_ZERO || binormal.length() <= EFF_ZERO {
            return Ok(None);
        }
        Ok(Some((normal.unitize()?, binormal.unitize()?)))
    };

    let (Some((n1, b1)), Some((n2, b2))) = (eval_side(eu)?, eval_side(rad)?) else {
        return Ok(None);
    };
    let first_dot = n2.dot(b1);
    let second_dot = n1.dot(b2);
    if !first_dot.is_finite() || !second_dot.is_finite() {
        return Ok(None);
    }
    if first_dot < -EFF_ZERO && second_dot < -EFF_ZERO {
        Ok(Some(EdgeConvexity::Concave))
    } else if first_dot > EFF_ZERO && second_dot > EFF_ZERO {
        Ok(Some(EdgeConvexity::Convex))
    } else {
        Ok(None)
    }
}

/// Computes the exact parameter of `point` along `edge_id`'s curve (analytically along the
/// infinite line when linear, else via `drop_point`).
pub fn side_edge_param(k: &Kernel, target: &Brep, edge_id: EdgeId, point: Point3) -> Result<f64> {
    let curve = edge::curve(target, edge_id)?
        .ok_or_else(|| SolidError::invalid_input(OP_BRIDGE, "side edge without curve"))?;
    let ivl = edge::interval(target, edge_id)?;
    let p_a = curve.evaluate_point(k, ivl.min())?;
    let p_b = curve.evaluate_point(k, ivl.max())?;
    let ab = p_b - p_a;
    let len2 = ab.dot(ab);
    if len2 > EFF_ZERO && curve.is_line(k, 10, 1e-6)?.is_some() {
        let frac = (point - p_a).dot(ab) / len2;
        return Ok(ivl.min() + (ivl.max() - ivl.min()) * frac);
    }
    let dropped = curve.drop_point(
        k,
        &ivl,
        point,
        None,
        BIG_DOUBLE,
        None,
        SolverOperation::Minimize,
    )?;
    if dropped.success {
        Ok(dropped.parameter)
    } else {
        Ok(ivl.min())
    }
}
