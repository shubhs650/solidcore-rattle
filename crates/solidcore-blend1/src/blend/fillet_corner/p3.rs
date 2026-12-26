// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::p3` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use crate::blend::blend_corner::{BlendCornerEvent, BlendEnd};
use crate::blend::fillet_corner::p1;
use crate::blend::fillet_corner::topology::{
    check_tangential_edgeuse_at_parameter, corner_input, is_tangent_seam_at_vertex,
    no_original_face, set_up, shape_not_built,
};
use crate::blend::fillet_geom::p1::FilStatus;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletCornerType;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletErrorType;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_geom::p1::FilletVertex;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
pub(crate) use crate::blend::ids::FilletCornerKind;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, CornerInput, CornerPatchMiss, CornerShape, FilletSetUp};
use crate::error::{ignored, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{rad_to_deg, Point3, Vec3, BIG_DOUBLE};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::{p1 as eu1, p2 as eu2};
use crate::topology::{
    edge, vertex as vertex_of, Brep, EdgeId, EdgeuseId, FaceId, VertexId, VertexuseId,
};

pub const OP_CREATE: &str = "blend::fillet_corner::p3::create";
pub const OP_PATCH: &str = "blend::fillet_corner::p3::create_corner_patch";
pub const OP_3X2: &str = "blend::fillet_corner::p3::create_corner_patch_3x2";
pub const OP_NX2_PATCH: &str = "blend::fillet_corner::p3::create_corner_patch_nx2";
pub const OP_TOPO: &str = "blend::fillet_corner::p3::adjust_topology";
pub const OP_JOIN: &str = "blend::fillet_corner::p3::join_with";

/// `SM_BIG_DOUBLE`.
pub const SM_BIG_DOUBLE: f64 = BIG_DOUBLE;

// ---- co-ported records --------------------------------------------------------------

/// An object identity recorded in [`FilletExecutiveData::error`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum ExecutiveErrorObject {
    /// A vertex of the B-rep being filleted (`m_cpVertex`).
    TargetVertex(VertexId),
    /// A fillet vertex of the pseudo B-rep (`SmFilletVertex*`).
    FilletVertex(VertexId),
    /// The fillet surface of a [`FilletGeomId`] (`pFilletGeom->GetFilletSurface()`).
    FilletGeomSurface(FilletGeomId),
    /// A target face's surface (`extended = false`) or registered extended surface
    /// (`extended = true`, `m_vExtendedSurfacesMap`).
    TargetFaceSurface {
        /// Target face id.
        face: FaceId,
        /// Whether the surface came from `extended_surfaces_map`.
        extended: bool,
    },
    /// The temporary planar end-face surface constructed by `CalcFilletIntSideFace`
    /// when `!corner.is_extended_surface_patch()`.
    TempEndPlane(EdgeId),
    /// The cap plane of an End at a smooth vertex (`GetEndCapSurface()`, the fork's
    /// 41a39ec), whose corner's end rib is this edge.
    EndCap(EdgeId),
}

/// Not upstream (#10876): an Nx1 End whose rib and cap span the end face and the wall across
/// the cliff's tangent seam ([`FilletCorner::seam_cap`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SeamCap {
    /// The fillet vertex S where the rib crosses the seam's line (placed by the topology).
    pub split_vertex: VertexId,
    /// The corner's rail end that is not the tangent end (on the wall's rim).
    pub rail_vertex: VertexId,
    /// The end face, the cap piece at the tangent end lies on (its extension).
    pub end_face: FaceId,
    /// The wall, the cap piece at the rail end lies on (its extension).
    pub wall: FaceId,
    /// W, where the seam meets the cap's side edge: the caps' other common point.
    pub seam_point: Point3,
}

/// The fillet B-rep of [`CornerEnv::fillet`] and the notification environment of its
/// entities (the face makers notify the new faces, edges and edge uses).
#[derive(Debug)]
pub struct CornerFilletBrep<'a> {
    /// The B-rep (`m_pFilletBrep`).
    pub brep: &'a mut Brep,
    /// The notification environment of `brep`'s entities.
    pub notify: edge::NotifyEnv<'a>,
}

pub fn invalid(op: &'static str, reason: &'static str) -> SolidError {
    SolidError::invalid_input(op, reason)
}

/// The `SmBSplineCurve` part of a curve (`SM_CAST_PTR(SmBSplineCurve, ...)`: the
/// analytic curves derive from it upstream).
pub fn bspline_part(curve: &Curve) -> Option<BSplineCurve> {
    match curve.kind() {
        CurveKind::BSpline(c) => Some(c.clone()),
        CurveKind::Line(c) => Some(c.base.clone()),
        CurveKind::Ellipse(c) => Some(c.base().clone()),
        CurveKind::Hyperbola(c) => Some(c.base().clone()),
        CurveKind::Parabola(c) => Some(c.base().clone()),
        _ => None,
    }
}

/// A miss of the corner's patch step at `op` ([`BlendFailure::CornerPatchNotMade`]), with
/// the miss's status.
#[track_caller]
pub fn patch_miss(op: &'static str, miss: CornerPatchMiss) -> SolidError {
    SolidError::blend(op, BlendFailure::CornerPatchNotMade(miss))
}

/// A fillet edge's primary edge use `eu` without its mate
/// ([`FilletSetUp::PrimaryEdgeUseMate`], `SM_ERR_NULL_POINTER`).
pub fn no_mate(op: &'static str, eu: EdgeuseId) -> SolidError {
    set_up(
        op,
        FilletSetUp::PrimaryEdgeUseMate,
        Some(EntityRef::Edgeuse(eu)),
        SM_ERR_NULL_POINTER,
    )
}

/// `SmBSplineCurve::JoinWith` (virtual) on an edge's curve: the `SmLine` and `SmEllipse`
/// overrides for those kinds, the B-spline join on the `SmBSplineCurve` part otherwise
/// (shared with unit `blend.fillet_removal`).
pub fn join_with(
    k: &Kernel,
    this: &mut Curve,
    this_at_end: bool,
    other: &mut Curve,
    other_at_end: bool,
) -> Result<()> {
    join_with_gap(k, this, this_at_end, other, other_at_end, None)
}

/// [`join_with`] with `JoinWith`'s optional `pGapTolerance` (`None`: the curves'
/// default).
pub fn join_with_gap(
    k: &Kernel,
    this: &mut Curve,
    this_at_end: bool,
    other: &mut Curve,
    other_at_end: bool,
    gap_tolerance: Option<f64>,
) -> Result<()> {
    let owner = this.owner();
    match this.kind_mut() {
        CurveKind::Line(l) => l.join_with(
            u64::from(this_at_end),
            other,
            u64::from(other_at_end),
            gap_tolerance,
        ),
        CurveKind::Ellipse(e) => e.join_with(
            k,
            u64::from(this_at_end),
            other,
            u64::from(other_at_end),
            gap_tolerance,
            owner,
        ),
        kind => {
            // (`SM_CAST_PTR` gives NULL, dereferenced: SM_ERR_NULL_POINTER; the join is
            // shared with fillet removal, so its cause is not the corner's)
            let not_bspline = |kind: &'static str| {
                SolidError::blend(OP_JOIN, BlendFailure::JoinCurveNotBSpline { kind })
            };
            let this_name = kind.name();
            let other_name = other.kind().name();
            let this_base = bspline_part_mut(kind).ok_or_else(|| not_bspline(this_name))?;
            let other_base =
                bspline_part_mut(other.kind_mut()).ok_or_else(|| not_bspline(other_name))?;
            this_base.join_with(k, this_at_end, other_base, other_at_end, gap_tolerance)
        }
    }
}

/// The `SmBSplineCurve` part of a curve, mutable (mirrors [`bspline_part`]).
fn bspline_part_mut(kind: &mut CurveKind) -> Option<&mut BSplineCurve> {
    match kind {
        CurveKind::BSpline(c) => Some(c),
        CurveKind::Line(c) => Some(&mut c.base),
        CurveKind::Ellipse(c) => Some(c.base_mut()),
        CurveKind::Hyperbola(c) => Some(c.base_mut()),
        CurveKind::Parabola(c) => Some(c.base_mut()),
        _ => None,
    }
}

/// Not upstream (#10876): the reason [`FilletCorner::create`] refuses a corner of four edges
/// where a convex and a concave blend meet, other than the Mixed corner (one continuing
/// the other across a tangent seam).
pub const MIXED_CORNER_OF_FOUR_EDGES: &str = "a convex and a concave round meeting at a \
    vertex of four edges are not supported unless one continues the other across a tangent \
    seam: they lie on opposite sides of their faces there and have no crossing to mitre on, \
    at any size (#10876)";

/// The reason of the [`SolidError::Unsupported`] that [`FilletCorner::create`] returns
/// (WR-710, #2256) for a
/// corner of two filleted edges of differing convexity whose rails cross before the
/// corner (see [`FilletCorner::create`]).
pub const MIXED_CORNER_RAILS_CROSS: &str =
    "a corner whose edges differ in convexity, where the rails cross, is not supported (#2256)";

/// Not upstream (SolidCraft #23136, #35737): whether the faces at `vertex` are planes,
/// a face that both `edge1` and `edge2` bound (their common face) left out of the test.
///
/// # Errors
/// Those of the topology reads.
pub fn faces_off_the_common_one_are_planes(
    b: &Brep,
    vertex: VertexId,
    edge1: EdgeId,
    edge2: EdgeId,
) -> Result<bool> {
    let of1 = edge::faces(b, edge1, None)?;
    let of2 = edge::faces(b, edge2, None)?;
    for face in vertex_of::faces(b, vertex)? {
        if of1.contains(&face) && of2.contains(&face) {
            continue;
        }
        let surface = b.face(face)?.surface.as_ref();
        if !surface.is_some_and(|s| matches!(s.kind(), SurfaceKind::Plane(_))) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Not upstream (WR-710): whether the filleted edges `edge1` and `edge2` of a 3x2
/// mixed-convexity corner leave `vertex` along one tangent, within `ang_tol_deg`
/// degrees and in the same sense. Their common face then closes to a cusp at the
/// vertex (its corner angle between them is zero), so the two rails, each set the
/// blend's size into that face, cross each other before they reach the corner: the
/// convex blend's rail runs past the concave edge and the concave blend's rail past the
/// convex edge. (Two edges of one tangent leaving the vertex in opposite senses, an
/// edge running on smoothly into the other, are not this case.) `false` for one edge
/// given twice (two filleted uses of the same edge), a closed edge, a tangent that
/// cannot be evaluated or one shorter than `SM_EFF_ZERO`.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an edge without a curve.
pub fn mixed_corner_rails_cross(
    k: &Kernel,
    b: &Brep,
    vertex: VertexId,
    edge1: EdgeId,
    edge2: EdgeId,
    ang_tol_deg: f64,
) -> Result<bool> {
    if edge1 == edge2 {
        return Ok(false); // two uses of one edge, not two edges
    }
    // the tangent of `e` at `vertex`, pointing away from it
    let leaving = |e: EdgeId| -> Result<Option<Vec3>> {
        let start = edge::start_vertex(b, e)? == Some(vertex);
        let end = edge::end_vertex(b, e)? == Some(vertex);
        if start == end {
            return Ok(None); // closed at the vertex, or not on it
        }
        let curve =
            edge::curve(b, e)?.ok_or_else(|| invalid(OP_CREATE, "filleted edge without curve"))?;
        let interval = edge::interval(b, e)?;
        let t = if start {
            interval.min()
        } else {
            interval.max()
        };
        let pv = ignored(curve.evaluate(k, t, 1, true, true))?;
        let Some(&[_, d, ..]) = pv.as_deref() else {
            return Ok(None);
        };
        if d.length_squared() <= crate::math::EFF_ZERO * crate::math::EFF_ZERO {
            return Ok(None);
        }
        Ok(Some(if start { d } else { -d }))
    };
    let (Some(d1), Some(d2)) = (leaving(edge1)?, leaving(edge2)?) else {
        return Ok(false);
    };
    let ang = ignored(d1.angle_between(d2))?;
    Ok(ang.is_some_and(|a| rad_to_deg(a) < ang_tol_deg))
}

/// An endpoint tangent for the face-closing test: an unevaluable tangent cannot match,
/// but cancellation stops the walk.
pub fn face_closing_tangent(
    evaluated: Result<crate::topology::edgeuse::p3::NormalizedEval>,
) -> Result<Option<Vec3>> {
    match evaluated {
        Ok(e) => Ok(e
            .first_deriv
            .filter(|d| d.length_squared() > crate::math::EFF_ZERO * crate::math::EFF_ZERO)),
        Err(e) if e.is_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// Whether faces `walls` are tangent at the middle of edge `e` (on both): their unit normals there
/// are parallel or opposite within `tangency_tol_radians`. `false` where a normal cannot be read
/// (a pole).
///
/// # Errors
///
/// Those of the evaluation and the curvature reads.
pub fn walls_tangent_at_middle(
    k: &Kernel,
    b: &mut Brep,
    e: EdgeId,
    walls: [FaceId; 2],
    tangency_tol_radians: f64,
) -> Result<bool> {
    let Some(curve) = edge::evaluation_curve(b, e)? else {
        return Ok(false);
    };
    let middle = curve.evaluate_point(k, b.edge(e)?.interval.evaluate(0.5))?;
    let mut normals = Vec::new();
    for f in walls {
        let Some(p) = crate::query::continuity::principal_curvatures(k, b, f, middle)? else {
            return Ok(false);
        };
        normals.push(p.normal);
    }
    let [n0, n1] = normals.as_slice() else {
        return Ok(false);
    };
    let sine = n0.cross(*n1).length() / (n0.length() * n1.length());
    Ok(sine.is_finite() && sine <= crate::math::det::sin(tangency_tol_radians))
}

/// Whether the middle of edge `e` lies on face `f` (on it, its edges or vertices, within the
/// face's zone tolerance): for [`walls_touch_beside_closing_face`].
///
/// # Errors
///
/// Those of the evaluation and the point classification.
pub fn edge_middle_on_face(k: &Kernel, b: &mut Brep, e: EdgeId, f: FaceId) -> Result<bool> {
    use crate::intersect::point_class::PointClassification;
    use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
    let Some(curve) = edge::evaluation_curve(b, e)? else {
        return Ok(false);
    };
    let middle = curve.evaluate_point(k, b.edge(e)?.interval.evaluate(0.5))?;
    let zone = crate::geom::tol::zone_tol3d(k, b.face(f)?.tolerance);
    let mut class = PointClassification::new(zone);
    point_3d_classify(
        k,
        b,
        f,
        middle,
        zone,
        true,
        &mut class,
        Point3dClassifyOptions::default(),
    )?;
    Ok(matches!(
        class.point_class(),
        PointClassType::Face | PointClassType::Edge | PointClassType::Vertex
    ))
}

/// `sm_TestG1Continuity` (unit `blend.fillet_corner_p1`).
pub fn test_g1_continuity(
    k: &Kernel,
    b: &Brep,
    vertex: VertexId,
    edge1: EdgeId,
    edge2: EdgeId,
    ang_tol_deg: f64,
) -> Result<bool> {
    Ok(p1::test_g1_continuity(k, b, Some(vertex), Some(edge1), Some(edge2), ang_tol_deg)?.0)
}
