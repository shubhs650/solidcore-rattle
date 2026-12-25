// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_removal::ring` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{
    bspline_part, bspline_part_with_nurb, curve_without_net, defect, edge_curve, edge_vertex,
    editing_disabled, face_surface, glue_edges, have, null, own, own_edge_curve, refused,
    set_vertex_point, stopped, OP, TANGENCY_TOL_DEG,
};
use crate::blend::fillet_section::interval::{box3, Ivl};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, RemovalInput, RemovalRefusal as R, RemovalStop};
use crate::error::{ignore_status, EntityRef, Failure, Result, SolidError};
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::NotifyOperation;
use crate::geom::solution_array::SolutionType;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, PI};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::cone::Cone;
use crate::surface::extend::Continuity;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::plane::Plane;
use crate::surface::side::BoxSide;
use crate::surface::surface::exact_pieces::certified_lift;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p2::{self as brep_p2, NotifyArg};
use crate::topology::brep::p3::{self as brep_p3, with_kernel_callbacks, DeleteFaceOptions};
use crate::topology::edge::{self, SetCurveOptions};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p1::UvTrimCurveArg;
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3::{get_or_create_uv_trim_curve, normalized_evaluate_read_only};
use crate::topology::topology_traverser::Marks;
use crate::topology::{shell, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

/// Not upstream (T-7756): the second piece of a rail split in two and the vertex the two
/// pieces are joined at ([`RingFilletRemoval::splits`]). A tangent face whose seam an
/// earlier edit moved (a pipe's wall rebuilt by a fillet at its other end) meets the ring
/// at a vertex of its own, away from the ring's seam.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SplitRail {
    pub piece: EdgeId,
    pub join: VertexId,
}

/// Not upstream: a ring chamfer's neighbour `band` whose far rail `far` lies on the apex
/// circle (a groove's chamfer beside a plug joined back into its hole): the neighbour across the
/// chamfer's other rail runs on to `far`, so the band is left with no area and goes too, and the
/// face beyond `far` meets the other neighbour along it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Consumed {
    pub band: FaceId,
    pub far: EdgeId,
}

pub fn commit_ring_removal(
    k: &mut Kernel,
    b: &mut Brep,
    edit: impl FnOnce(&mut Kernel, &mut Brep) -> Result<()>,
) -> Result<()> {
    Context::with_committed_notifications(k, |k| {
        b.with_rollback_untouched(|b| edit(k, b), Result::is_ok)
    })
}

/// Not upstream: which rails a ring removal takes, a fillet's or a chamfer's.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RingRails {
    /// Both rails are tangent to their faces, within this many degrees.
    Tangent(f64),
    /// Neither rail is tangent: the sharp edge is where the two neighbours meet about the axis.
    Chamfer,
}

/// A coaxial axis: a point on it and its unit direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Axis {
    /// A point on the axis.
    pub origin: Point3,
    /// The axis's unit direction.
    pub dir: Vec3,
}

/// A surface's line in the `(r, z)` half-plane of `axis`, if it is a plane or a coaxial cone.
#[must_use]
pub fn profile_line(s: &Surface, axis: &Axis, tol: f64) -> Option<([f64; 2], [f64; 2])> {
    match s.kind() {
        SurfaceKind::Plane(p) => {
            let (origin, normal, _) = p.is_planar();
            if !normal.is_parallel_to(axis.dir, EFF_ZERO_DEG) {
                return None;
            }
            let z = (origin - axis.origin).dot(axis.dir);
            Some(([0.0, z], [1.0, 0.0]))
        }
        SurfaceKind::Cone(c) => {
            let cn = c.canonical();
            let dir = cn.origin.z_axis();
            if !dir.is_parallel_to(axis.dir, EFF_ZERO_DEG) {
                return None;
            }
            let rel = cn.origin.origin() - axis.origin;
            let z = rel.dot(axis.dir);
            if (rel - axis.dir * z).length() > tol {
                return None;
            }
            let sense = if dir.dot(axis.dir) < 0.0 { -1.0 } else { 1.0 };
            let slope = sense * det::tan(cn.semi_angle_deg.to_radians());
            let norm = det::hypot(slope, 1.0);
            Some(([cn.radius, z], [slope / norm, 1.0 / norm]))
        }
        _ => None,
    }
}

/// Not upstream: the intersection `(r, z)` of two profile lines, `None` when parallel.
#[must_use]
pub fn profile_apex(a: ([f64; 2], [f64; 2]), b: ([f64; 2], [f64; 2])) -> Option<[f64; 2]> {
    let (p1, d1) = a;
    let (p2, d2) = b;
    let cross = d1[0] * d2[1] - d1[1] * d2[0];
    if cross.abs() <= EFF_ZERO {
        return None;
    }
    let w = [p2[0] - p1[0], p2[1] - p1[1]];
    let s = (w[0] * d2[1] - w[1] * d2[0]) / cross;
    Some([p1[0] + s * d1[0], p1[1] + s * d1[1]])
}

pub fn profile_point(axis: &Axis, p: Point3) -> [f64; 2] {
    let rel = p - axis.origin;
    let z = rel.dot(axis.dir);
    [(rel - axis.dir * z).length(), z]
}

/// Not upstream: a ring chamfer's rail in the `(r, z)` profile: where it is, the unit direction
/// into the neighbour across it, and that neighbour.
pub struct ProfileRail {
    pub at: [f64; 2],
    pub into: [f64; 2],
    pub edge: EdgeId,
    pub across: FaceId,
}

/// `pE->GetFaces(sFaces)`.
pub fn edge_faces(b: &Brep, e: EdgeId) -> Result<Vec<FaceId>> {
    edge::faces(b, e, None)
}

/// Not upstream (T-7756): the vertices `[p, q]` of a rail split in two, `a` running from
/// `p` to `q` and `piece` from `q` back to `p`; `None` for edges that are no such pair.
pub fn split_pair(b: &Brep, a: EdgeId, piece: EdgeId) -> Result<Option<[VertexId; 2]>> {
    let ends = |e: EdgeId| -> Result<Option<(VertexId, VertexId)>> {
        Ok(edge::start_vertex(b, e)?.zip(edge::end_vertex(b, e)?))
    };
    match (ends(a)?, ends(piece)?) {
        (Some((p, q)), Some((q1, p1))) if p != q && p1 == p && q1 == q => Ok(Some([p, q])),
        _ => Ok(None),
    }
}

pub fn is_circle(curve: &Curve) -> bool {
    matches!(curve.kind(), CurveKind::Ellipse(ellipse) if ellipse.is_circle())
}

/// A curved seam with no crossing and no proved continuation: a named stop. The global
/// intersector finding no crossing proves nothing about the seam stopping short, so nothing
/// is proved inexact either (#15034 rule 5).
#[track_caller]
pub fn curved_seam_without_crossing() -> SolidError {
    stopped(RemovalStop::SeamContinuationNotFound)
}
