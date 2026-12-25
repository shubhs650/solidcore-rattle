// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::p2` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_corner::p1::{
    check_face_complimentary_corner_concavity, test_g1_continuity,
};
use crate::blend::fillet_corner::p1::{
    create_planar_surface, create_srf_of_revolution, fillet_radius,
};
use crate::blend::fillet_corner::p3::move_vertexuse;
use crate::blend::fillet_corner::p3::primary_eu;
use crate::blend::fillet_corner::p3::set_vertex_point;
use crate::blend::fillet_corner::topology::{corner_input, no_original_face, set_up};
use crate::blend::fillet_custom_solver::SurfaceId;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_geom::p1::{
    FilStatus, FilletBrep, FilletCornerId, FilletCornerType, FilletEdgeType, FilletGeomId,
    FilletGeomType, FilletSolverId, FilletVertex, FilletVertexType,
};
use crate::blend::fillet_geom::p1::{FilletErrorType, SplitHints};
use crate::blend::fillet_geom::p2::{srf_srf_intersection, SrfSrfOptions};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_section::section::{GnSectionFsg, GN_DEFAULT_THUMBWEIGHT};
use crate::blend::fillet_solver::p1::FilletExecutiveRef;
use crate::blend::fillet_solver::p1::FilletSolverType;
use crate::blend::fillet_solver::p1::FilletSurfaceGenerator;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::blend::fillet_standard_solver::p1::FilletLaw;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, CornerInput, CornerPatchMiss, FilletSetUp, SolverFailure};
use crate::error::{ignored, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::SolutionObject;
use crate::geom::vector2d::Point2;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::PointClassType;
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::{rad_to_deg, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::knots::Side;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face_p2;
use crate::topology::ObjectHandle;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId, VertexuseId};
use std::collections::BTreeMap;

const OP_CONCAVE: &str = "blend::fillet_corner::p2::find_concave_edgeuses";
pub const OP_CONVEX_TOPO: &str = "blend::fillet_corner::p2::adjust_topology_convex_nxn";
pub const OP_ANALYTIC: &str = "blend::fillet_corner::p2::make_analytic_corner_surface";
pub const OP_VAR_RAD: &str = "blend::fillet_corner::p2::make_variable_radius_fillet";

/// `SM_BIG_DOUBLE`.
pub const SM_BIG_DOUBLE: f64 = BIG_DOUBLE;
pub const OP_CONCAVE_TOPO: &str = "blend::fillet_corner::p2::adjust_concave_corner_topology";
pub const OP_TANGENT_SOLVER: &str = "blend::fillet_corner::p2::tangent_fillet_solver";

/// `sm_FindConcaveEdgeuses`: the first pair of consecutive edge uses of `all_eus`
/// (cyclically, starting with the last and the first) that bound a concave face corner
/// at `vertex` (`sm_CheckFaceComplimentaryCornerConcavity` without a reference edge use),
/// as `[previous, current]`; empty when no pair does.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an empty `all_eus` (upstream indexes past the
/// array); those of [`check_face_complimentary_corner_concavity`].
pub fn find_concave_edgeuses(
    k: &Kernel,
    b: &mut Brep,
    vertex: VertexId,
    all_eus: &[EdgeuseId],
) -> Result<Vec<EdgeuseId>> {
    let Some(&last) = all_eus.last() else {
        return Err(SolidError::invalid_input(
            OP_CONCAVE,
            "no edge uses (upstream indexes past the array)",
        ));
    };
    let mut concave = Vec::new();
    let mut prev = last;
    for &curr in all_eus {
        if check_face_complimentary_corner_concavity(k, b, vertex, prev, curr, None)? {
            concave.push(prev);
            concave.push(curr);
            return Ok(concave);
        }
        prev = curr;
    }
    Ok(concave)
}

/// Extends a concave corner's side surface past every side of its natural domain by
/// `distance`.
///
/// The surface is converted to its analytic kind first so planar B-spline nets widen as
/// planes by any distance. When that produces (or starts from) an open surface of
/// revolution whose generator is not a circle arc, [`Surface::extended_sides`] leaves the
/// sides around the axis unextended (`SideExtension::AroundAxis`). In that case, widen
/// the revolution's angular sweep around its axis by the angle corresponding to
/// `distance` at `corner_points` (capped at a quarter of the open turn on each side so the
/// widened sweep stays strictly below a full turn) before extending along the generator.
pub fn extend_concave_side_surface(
    k: &Kernel,
    side_surface: &Surface,
    corner_points: [Point3; 2],
    distance: f64,
) -> Result<Surface> {
    let analytic = side_surface.copy_and_add_analytics(k)?;
    let extended = analytic.extended_sides(
        k,
        &crate::surface::side::BoxSide::ALL,
        crate::surface::extend::Continuity::Tangent,
        distance,
    )?;
    if !extended
        .sides
        .contains(&crate::surface::extend::SideExtension::AroundAxis)
    {
        return Ok(extended.surface);
    }
    let Some(widened) = widen_revolution_sweep_around_axis(k, &analytic, corner_points, distance)?
    else {
        return Ok(extended.surface);
    };
    widened
        .extended_sides(
            k,
            &crate::surface::side::BoxSide::ALL,
            crate::surface::extend::Continuity::Tangent,
            distance,
        )?
        .surface
        .copy_and_add_analytics(k)
}

/// Widens an open [`crate::surface::surf_of_revolution::SurfOfRevolution`] (or offset
/// stack wrapping one) around its revolution axis on both sweep ends by the angle
/// corresponding to arc length `distance` at `corner_points`, capped at a quarter of the
/// remaining open turn on each side. Returns `Ok(None)` when the surface is not an open
/// surface of revolution or no positive widening applies.
fn widen_revolution_sweep_around_axis(
    k: &Kernel,
    surface: &Surface,
    corner_points: [Point3; 2],
    distance: f64,
) -> Result<Option<Surface>> {
    if !(distance.is_finite() && distance > 0.0) {
        return Ok(None);
    }
    let mut offsets = Vec::new();
    let mut carrier = surface;
    while let crate::surface::surface::SurfaceKind::OffsetSurface(o) = carrier.kind() {
        offsets.push(o.offset_distance());
        carrier = o.base_surface();
    }
    let crate::surface::surface::SurfaceKind::SurfOfRevolution(rev) = carrier.kind() else {
        return Ok(None);
    };
    let dom = rev.step_uv_domain();
    let u_min = dom.min().x;
    let u_max = dom.max().x;
    let open_deg = 360.0 - (u_max - u_min);
    if !(open_deg.is_finite() && open_deg > 0.0) {
        return Ok(None);
    }
    let pos = rev.position();
    let origin = pos.origin();
    let axis = pos.z_axis().unitize_or_z();
    let mut min_radius: Option<f64> = None;
    for p in corner_points {
        let v = p - origin;
        let rad = (v - axis * v.dot(axis)).length();
        if rad.is_finite() && rad > EFF_ZERO {
            min_radius = Some(match min_radius {
                Some(cur) => cur.min(rad),
                None => rad,
            });
        }
    }
    let Some(radius) = min_radius else {
        return Ok(None);
    };
    let delta_deg = rad_to_deg(distance / radius).min(0.25 * open_deg);
    if !(delta_deg.is_finite() && delta_deg > EFF_ZERO) {
        return Ok(None);
    }
    let mut widened = rev.clone_exact();
    let new_dom = crate::geom::extent2d::Extent2d::from_bounds(
        u_min - delta_deg,
        dom.min().y,
        u_max + delta_deg,
        dom.max().y,
    );
    widened.adjust_step_uv_domain(k, &new_dom)?;
    let mut out = Surface::from(widened);
    for &d in offsets.iter().rev() {
        out = Surface::from(crate::surface::offset_surface::OffsetSurface::new(
            k,
            d,
            out,
            true,
            crate::surface::offset_surface::SS_UNKNOWN,
        )?);
    }
    Ok(Some(out))
}

/// A miss of the corner's surface step at `op` ([`BlendFailure::CornerPatchNotMade`]), with
/// the miss's status.
#[track_caller]
pub fn patch_miss(op: &'static str, miss: CornerPatchMiss) -> SolidError {
    SolidError::blend(op, BlendFailure::CornerPatchNotMade(miss))
}

/// An edge use `eu` of a corner edge or rail without its fillet geometry
/// ([`CornerInput::EdgeUseWithoutFilletGeometry`]), status `status` (the site's).
pub fn no_fillet_geom(op: &'static str, eu: EdgeuseId, status: i32) -> SolidError {
    corner_input(
        op,
        CornerInput::EdgeUseWithoutFilletGeometry,
        Some(EntityRef::Edgeuse(eu)),
        status,
    )
}

/// A cross-section's edge use `eu` spanning no fillet geometry
/// ([`FilletSetUp::CrossSectionGeom`]), status `status` (the site's).
pub fn no_cross_section_geom(op: &'static str, eu: EdgeuseId, status: i32) -> SolidError {
    set_up(
        op,
        FilletSetUp::CrossSectionGeom,
        Some(EntityRef::Edgeuse(eu)),
        status,
    )
}

/// A rail `rail` without its curve ([`FilletSetUp::RailCurve`], `SM_ERR_NULL_POINTER`).
pub fn no_rail_curve(op: &'static str, rail: EdgeId) -> SolidError {
    set_up(
        op,
        FilletSetUp::RailCurve,
        Some(EntityRef::Edge(rail)),
        SM_ERR_NULL_POINTER,
    )
}

/// A corner edge `e` of the pseudo-B-rep without its curve
/// ([`CornerInput::EdgeWithoutCurve`]), status `status` (the site's).
pub fn no_curve(op: &'static str, e: EdgeId, status: i32) -> SolidError {
    corner_input(
        op,
        CornerInput::EdgeWithoutCurve,
        Some(EntityRef::Edge(e)),
        status,
    )
}

/// A face `face` a rail or the corner lies on without its surface
/// ([`BlendFailure::FaceHasNoSurface`] at the face, `SM_ERR_NULL_POINTER`: upstream `NER`).
pub fn no_surface(op: &'static str, face: FaceId) -> SolidError {
    Failure::new(op, BlendFailure::FaceHasNoSurface)
        .with_status(SM_ERR_NULL_POINTER)
        .at(EntityRef::Face(face))
        .into_error()
}

/// The corner vertex `v` without its use at a rail's end
/// ([`FilletSetUp::RailEndVertexUse`], `SM_ERR_NULL_POINTER`).
pub fn no_rail_end_use(op: &'static str, v: VertexId) -> SolidError {
    set_up(
        op,
        FilletSetUp::RailEndVertexUse,
        Some(EntityRef::Vertex(v)),
        SM_ERR_NULL_POINTER,
    )
}

/// The fillet geometry `fillet_geom` of the edge `e` without its fillet surface
/// ([`BlendFailure::Solver`]: [`SolverFailure::FilletGeomWithoutSurface`] at the edge,
/// `SM_ERR_NULL_POINTER`: upstream `NER`).
pub fn no_fillet_surface(
    op: &'static str,
    fillet_geom: FilletGeomId,
    e: EdgeId,
) -> SolidError {
    Failure::new(
        op,
        BlendFailure::Solver(SolverFailure::FilletGeomWithoutSurface { fillet_geom }),
    )
    .at(EntityRef::Edge(e))
    .into_error()
}

/// A call whose failing status upstream turns into a soft `FALSE` / `SM_ERR` return
/// (`if (SM_SUCCESS != f(..)) return FALSE;`): `None` on failure;
/// [`SolidError::Unported`] and [`SolidError::InvalidInput`] (undefined upstream) still
/// propagate.
pub fn soft<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e)
            if matches!(
                e,
                SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }
                    | SolidError::InvalidInput { .. }
                    | SolidError::PortInvariant { .. }
            ) || e.is_not_certified() =>
        {
            Err(e)
        }
        Err(_) => Ok(None),
    }
}

/// `SM_CAST_PTR(SmBSplineCurve, pCurve)` succeeds: a B-spline or one of the analytic
/// curves derived from it.
pub const fn is_b_spline_kind(c: &Curve) -> bool {
    matches!(
        c.kind(),
        CurveKind::BSpline(_)
            | CurveKind::Line(_)
            | CurveKind::Ellipse(_)
            | CurveKind::Hyperbola(_)
            | CurveKind::Parabola(_)
    )
}

pub fn invalid(op: &'static str, reason: &'static str) -> SolidError {
    SolidError::invalid_input(op, reason)
}

/// Not upstream (WR-645): whether `rail` lies on `surface` within `domain`, every one of
/// 9 evenly spaced points of it dropped there within `tol`. A drop that fails counts as
/// off the surface.
///
/// # Errors
///
/// [`SolidError::Unported`] from the evaluations and drops.
pub fn rail_on_surface(
    k: &Kernel,
    rail: &Curve,
    surface: &Surface,
    domain: &crate::geom::extent2d::Extent2d,
    tol: f64,
) -> Result<bool> {
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;
    let ivl = rail.natural_interval();
    for i in 0..=8u8 {
        let t = ivl.min() + f64::from(i) / 8.0 * (ivl.max() - ivl.min());
        let gap = rail.evaluate_point(k, t).and_then(|p| {
            surface.drop_point::<NoObject>(k, p, domain, &DropPointOptions::default())
        });
        match gap {
            Ok(drop) if drop.success && drop.gap <= tol => {}
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            _ => return Ok(false),
        }
    }
    Ok(true)
}

/// `m_vVertices[i]`.
pub fn vertex_at(vertices: &[VertexId], i: usize, op: &'static str) -> Result<VertexId> {
    vertices
        .get(i)
        .copied()
        .ok_or_else(|| SolidError::invalid_input(op, "vertex index"))
}

/// `SM_CAST_PTR(SmFace, pV->GetPointClassObject())`: the face a fillet vertex is
/// classified on, `None` for another kind or none.
pub fn point_class_face(pseudo: &FilletBrep, v: VertexId) -> Option<FaceId> {
    match pseudo.fillet_vertex(v).ok()?.point_class_object() {
        Some(EntityRef::Face(f)) => Some(f),
        _ => None,
    }
}

/// The surface of a face of the B-rep being filleted (`GetSurface()`, dereferenced).
pub fn face_surface<'b>(b: &'b Brep, f: FaceId, op: &'static str) -> Result<&'b Surface> {
    b.face(f)?
        .surface
        .as_ref()
        .ok_or_else(|| SolidError::invalid_input(op, "face without surface"))
}

/// `pEU->GetFilletGeom()`, or its mate's when it has none.
pub fn edgeuse_or_mate_geom(
    pseudo: &FilletBrep,
    eu: EdgeuseId,
    op: &'static str,
) -> Result<Option<FilletGeomId>> {
    let fg = pseudo.fillet_edgeuse(eu)?.fillet_geom();
    if fg.is_some() {
        return Ok(fg);
    }
    let mate = eu1::mate(pseudo.brep(), eu)?
        .ok_or_else(|| SolidError::invalid_input(op, "edge use without mate"))?;
    Ok(pseudo.fillet_edgeuse(mate)?.fillet_geom())
}

/// `pFilletGeom->GetFilletSolver()` of a fillet geometry (dereferenced).
pub fn geom_solver(pseudo: &FilletBrep, g: FilletGeomId, op: &'static str) -> Result<FilletSolverId> {
    pseudo
        .geom(g)?
        .fillet_solver()
        .ok_or_else(|| SolidError::invalid_input(op, "fillet geometry without solver"))
}

/// The surface of a rail index (`UVPos(lRailIndex)`).
pub const fn srf_index(rail_index: usize) -> SrfIndex {
    if rail_index == 0 {
        SrfIndex::First
    } else {
        SrfIndex::Second
    }
}

/// `pCurve->Evaluate(t, 1, TRUE, sPV)` (`SER`): the first derivative.
pub fn tangent_at(k: &Kernel, curve: &Curve, t: f64, op: &'static str) -> Result<Vec3> {
    curve
        .evaluate(k, t, 1, true, true)?
        .get(1)
        .copied()
        .ok_or_else(|| SolidError::invalid_input(op, "evaluation without derivative"))
}

/// `rTsectPnt.UVPos(0) = rFrom.UVPos(0); rTsectPnt.UVPos(1) = rFrom.UVPos(1)` on the
/// intersection point of vertex use `vu`.
pub fn copy_uv_pos(pseudo: &mut FilletBrep, vu: VertexuseId, from: &TsectPnt) -> Result<()> {
    let t = pseudo.fillet_vertexuse_mut(vu)?.tsect_pnt_mut();
    *t.uv_pos_mut(SrfIndex::First) = from.uv_pos(SrfIndex::First);
    *t.uv_pos_mut(SrfIndex::Second) = from.uv_pos(SrfIndex::Second);
    Ok(())
}

pub fn null_deref(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP_CONCAVE_TOPO, reason)
}

/// `new (m_pPseudoBrep) SmFilletVertex(this)` of type `SM_FV_RAIL_X_EDGEUSE` with its
/// point, original curve parameter and `SM_FIL_PROCESSED` status.
pub fn new_rail_x_edgeuse_vertex_in(
    k: &Kernel,
    pseudo: &mut FilletBrep,
    corner: Option<FilletCornerId>,
    point: Point3,
    t: f64,
) -> Result<VertexId> {
    let v = pseudo.brep_mut().add_vertex(point)?;
    let mut fv = FilletVertex::new(k, corner);
    fv.set_fillet_vertex_type(FilletVertexType::RailXEdgeuse);
    fv.set_original_t_param(t);
    fv.set_status(FilStatus::Processed);
    pseudo.insert_fillet_vertex(v, fv);
    Ok(v)
}

/// Radius law for [`FilletCorner::make_variable_radius_fillet_with`].
///
/// Not upstream (#30530): `start_rad`, `end_rad` and `opposite_rad` are computed numerically
/// from curve/surface drops (`~1e-14` rounding). When both flanking cross-sections share the
/// same radius `r` within the `1e-8` relative tolerance already used to check each cross
/// section's circularity, [`FilletLaw::bspline_elliptical`] collapses identically to the
/// constant radius `r` for every `outer_radius > r`; returning a constant [`FilletLaw::linear`]
/// whenever `opposite_rad` reaches `r` within `rad_tol` avoids `0 / 0` cancellation and stops
/// rounding at `opposite_rad == r` from flipping mirror-symmetric corners between variable-radius
/// and Coons patches. When the flanking radii differ, `opposite_rad` must clear both by `rad_tol`
/// so both semi-axes of the elliptical law remain non-degenerate.
pub fn corner_fillet_law(
    start_rad: f64,
    end_rad: f64,
    opposite_rad: f64,
    angle_span: f64,
) -> Result<FilletLaw> {
    let miss = || patch_miss(OP_VAR_RAD, CornerPatchMiss::OppositeRadiusNotLarger);
    if !start_rad.is_finite()
        || !end_rad.is_finite()
        || !opposite_rad.is_finite()
        || start_rad <= 0.0
        || end_rad <= 0.0
    {
        return Err(miss());
    }
    let max_flank = start_rad.max(end_rad);
    let rad_tol = max_flank * 1.0e-8;
    if (start_rad - end_rad).abs() <= rad_tol {
        if opposite_rad + rad_tol < max_flank {
            return Err(miss());
        }
        let r = 0.5 * (start_rad + end_rad);
        Ok(FilletLaw::linear(r, r, None))
    } else {
        if opposite_rad <= max_flank + rad_tol {
            return Err(miss());
        }
        FilletLaw::bspline_elliptical(start_rad, end_rad, opposite_rad, angle_span, 0.0, 0.0, None)
    }
}
