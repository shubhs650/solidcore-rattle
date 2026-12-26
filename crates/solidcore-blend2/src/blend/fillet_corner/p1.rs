// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_corner::p1::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::math::det;
use std::collections::BTreeMap;

use crate::blend::fillet_corner::p2::{
    is_b_spline_kind, no_cross_section_geom, no_curve, no_fillet_geom, no_fillet_surface,
    no_rail_curve, no_surface, patch_miss,
};
use crate::blend::fillet_corner::p3::CornerFilletBrep;
use crate::blend::fillet_corner::p3::ExecutiveErrorObject;
use crate::blend::fillet_corner::p3::FilletCornerKind;
use crate::blend::fillet_corner::topology::{
    corner_input, no_original_face, set_up, shape_not_built,
};
use crate::blend::fillet_custom_solver::{InitialValues, JacobianLoad, OffsetSurface, SurfaceId};
use crate::blend::fillet_geom::p1::FilStatus;
use crate::blend::fillet_geom::p1::FilletBrep;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletErrorType;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_geom::p1::FilletGeomType;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_section::section::{GnSectionFsg, GN_DEFAULT_THUMBWEIGHT};
use crate::blend::fillet_solver::p1::FilletExecutiveRef;
use crate::blend::fillet_solver::p1::FilletSolverType;
use crate::blend::fillet_solver::p1::FilletSurfaceGenerator;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::blend::fillet_standard_solver::p1::CONSTANT_RADIUS_FS_TYPE;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::{p2 as curve2, Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::blend::{
    BlendFailure, CornerInput, CornerPatchMiss, CornerShape, FilletSetUp, SolverFailure,
};
use crate::error::EntityRef;
use crate::error::{Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::matrix::Matrix;
use crate::geom::object::ObjectRef;
use crate::geom::vector2d::Point2;
use crate::intersect::point_class::PointClassType;
use crate::intersect::surface_intersector::p1::{IntersectionPointType, SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::{rad_to_deg, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::brep::{BrepFaceServices, FaceCaches};
use crate::surface::implicit::AnalyticSupport;
use crate::surface::plane::Plane;
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::{p1 as eu1, p3 as eu3};
use crate::topology::{
    edge, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, ObjectHandle, VertexId, VertexuseId,
};

use crate::blend::fillet_corner::g1::ignored;
pub(crate) use crate::blend::fillet_corner::g1::test_g1_continuity;
pub(crate) use crate::blend::fillet_corner::g1::NULL_DEREF;
pub(crate) use crate::blend::fillet_geom::p1::{check_seam_out, set_surface_closure};

const OP_FACE: &str = "blend::fillet_corner::p1::face_by_two_edgeuses";
const OP_TANGENTIAL: &str = "blend::fillet_corner::p1::check_tangential_edgeuse";
const OP_CONCAVITY: &str = "blend::fillet_corner::p1::check_face_complimentary_corner_concavity";
const OP_REVOLUTION: &str = "blend::fillet_corner::p1::create_srf_of_revolution";
const OP_PLANAR: &str = "blend::fillet_corner::p1::create_planar_surface";

/// The angle limit of `sm_CheckFaceComplimentaryCornerConcavity` ("Here we test against
/// 2 degrees").
const CONCAVITY_ANGLE_LIMIT_DEG: f64 = 2.0;

/// `pEU->EvaluateBinormal(t, FALSE, pnt, bin, pOptTangent, pOptNormal)` with the
/// status ignored (`SE`): binormal, tangent and face use normal, `SM_UNDEF_DOUBLE`
/// vectors when it fails.
fn evaluate_binormal(k: &Kernel, b: &mut Brep, eu: EdgeuseId, t: f64) -> Result<[Vec3; 3]> {
    let r = eu3::evaluate_binormal(k, b, eu, t, false, &eu3::BinormalOptions::default());
    let r = ignored(r.map(Some), None)?;
    Ok(match r {
        Some(e) => [e.binormal, e.tangent, e.face_normal],
        None => [Vec3::UNDEF, Vec3::UNDEF, Vec3::UNDEF],
    })
}

/// `pEU->GetRadial()`, dereferenced by every caller.
fn radial(b: &Brep, eu: EdgeuseId, op: &'static str) -> Result<EdgeuseId> {
    eu1::radial(b, eu)?.ok_or_else(|| SolidError::invalid_input(op, NULL_DEREF))
}

/// `pEU->GetEdge()`, dereferenced by every caller.
fn edge_of(b: &Brep, eu: EdgeuseId, op: &'static str) -> Result<EdgeId> {
    eu1::edge(b, eu)?.ok_or_else(|| SolidError::invalid_input(op, NULL_DEREF))
}

/// `sm_GetFaceByTwoEdgeuses`: the first face shared by the sectors of `eu1` and `eu2`
/// (each edge use's face and its radial's face, in that order), skipping the face of
/// `eu3` when given. `None` when either edge use is missing or no face is shared.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an edge use without a radial (upstream
/// dereferences null).
pub fn face_by_two_edgeuses(
    b: &Brep,
    eu1: Option<EdgeuseId>,
    eu2: Option<EdgeuseId>,
    eu3: Option<EdgeuseId>,
) -> Result<Option<FaceId>> {
    let (Some(eu1), Some(eu2)) = (eu1, eu2) else {
        return Ok(None);
    };

    // let sFaces1 = two faces attached to pEU1->Sector
    let faces1 = [eu1::face(b, eu1)?, eu1::face(b, radial(b, eu1, OP_FACE)?)?];
    // let sFaces2 = two faces attached to pEU2->Sector
    let faces2 = [eu1::face(b, eu2)?, eu1::face(b, radial(b, eu2, OP_FACE)?)?];
    let skip = match eu3 {
        Some(eu3) => Some(eu1::face(b, eu3)?),
        None => None,
    };

    for face1 in faces1 {
        // when asked skip pEU3->Face
        if skip == Some(face1) {
            continue;
        }
        for face2 in faces2 {
            // return 1st found common face
            if face1 == face2 {
                return Ok(face2);
            }
        }
    }
    Ok(None)
}

/// `sm_CheckTangentialEdgeuse`: whether the face use normals of `eu` and its radial
/// at the middle of the edge's interval are parallel within `ang_tol_deg` degrees
/// (the edge separates two tangential faces).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an edge use without an edge or radial (upstream
/// dereferences null); [`SolidError::Unported`] from `EvaluateBinormal`.
pub fn check_tangential_edgeuse(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    ang_tol_deg: f64,
) -> Result<bool> {
    let e = edge_of(b, eu, OP_TANGENTIAL)?;
    let t = edge::interval(b, e)?.evaluate(0.5);

    let [_, _, norm1] = evaluate_binormal(k, b, eu, t)?;
    let rad = radial(b, eu, OP_TANGENTIAL)?;
    let [_, _, norm2] = evaluate_binormal(k, b, rad, t)?;

    // Edge is adjacent to two tangential faces when the normals are parallel
    Ok(norm1.is_parallel_to(norm2, ang_tol_deg))
}

/// The binormal and the corner-outward tangent of `eu` at `corner` (the shared steps
/// of `sm_CheckFaceComplimentaryCornerConcavity` for each edge use).
fn corner_binormal(
    k: &Kernel,
    b: &mut Brep,
    corner: VertexId,
    eu: EdgeuseId,
) -> Result<(Vec3, Vec3)> {
    let vu = eu1::vertexuse(b, eu)?
        .ok_or_else(|| SolidError::invalid_input(OP_CONCAVITY, NULL_DEREF))?;
    let vert = vertexuse::vertex(b, vu)?;
    let orient = eu1::orientation(b, eu)?;

    // get parameter on pEU corresponding to CornerVert
    let at_corner = vert == Some(corner);
    let t = if (at_corner && orient == OrientType::Opposite)
        || (!at_corner && orient == OrientType::Same)
    {
        1.0
    } else {
        0.0
    };

    // get pEU tangent (pointing from corner into edge) and binormal at cornerVertex
    let e = edge_of(b, eu, OP_CONCAVITY)?;
    let ivl = edge::interval(b, e)?;
    let [bin, mut tangent, _] = evaluate_binormal(k, b, eu, ivl.evaluate(t))?;
    if !at_corner {
        // our corner vertex is the end of the edge, so flip the tangent to point away
        tangent = -tangent;
    }
    Ok((bin, tangent))
}

/// `sm_CheckFaceComplimentaryCornerConcavity`: whether the face corner at `corner`
/// bounded by `test_eu1` and `test_eu2` (both pointing out of the corner) is concave
/// (its inside angle runs from 180 degrees plus tolerance to 360). With `ref_eu` (an
/// edge use lying between them, which must separate tangential faces within 2 degrees,
/// else `false`) the face is `ref_eu`'s; without it the face the two edge uses share.
/// Each test edge use is replaced by its radial when the radial lies on that face; the
/// corner is concave when the dot product of each unit binormal with the other edge
/// use's unit tangent is below `-2 * PI / 180` (upstream compares it to the angle limit
/// in radians).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an edge use without a radial, vertex use or edge
/// (upstream dereferences null); [`SolidError::Unported`] from `EvaluateBinormal`.
pub fn check_face_complimentary_corner_concavity(
    k: &Kernel,
    b: &mut Brep,
    corner: VertexId,
    test_eu1: EdgeuseId,
    test_eu2: EdgeuseId,
    ref_eu: Option<EdgeuseId>,
) -> Result<bool> {
    // If pOptRefEU is given, it needs to be a tangential edge
    if let Some(ref_eu) = ref_eu {
        if !check_tangential_edgeuse(k, b, ref_eu, CONCAVITY_ANGLE_LIMIT_DEG)? {
            return Ok(false);
        }
    }

    // get face spanning the edgeuse->Edges or any old face connected to the pOptRefEU->edge
    let common_face = match ref_eu {
        Some(ref_eu) => eu1::face(b, ref_eu)?,
        None => face_by_two_edgeuses(b, Some(test_eu1), Some(test_eu2), None)?,
    };

    // let pEU2 and pEU1 be Edgeuses to common face from their respective edges
    let mut eu_a = test_eu1;
    let mut eu_b = test_eu2;
    let radial2 = radial(b, test_eu2, OP_CONCAVITY)?;
    if common_face == eu1::face(b, radial2)? {
        eu_b = radial2;
    }
    let radial1 = radial(b, test_eu1, OP_CONCAVITY)?;
    if common_face == eu1::face(b, radial1)? {
        eu_a = radial1;
    }

    let (bin1, tangent1) = corner_binormal(k, b, corner, eu_a)?;
    let (bin2, tangent2) = corner_binormal(k, b, corner, eu_b)?;

    // Check if binormal of each edgeuse is pointing opposite way of the tangent of the
    // other edgeuse (Unitize statuses ignored)
    let bin1 = bin1.unitize_or_z();
    let bin2 = bin2.unitize_or_z();
    let tangent1 = tangent1.unitize_or_z();
    let tangent2 = tangent2.unitize_or_z();

    let val1 = bin1.dot(tangent2);
    let val2 = bin2.dot(tangent1);

    // SM_DEG2RAD(-dAngleLimitDegrees)
    let limit_rad = (-CONCAVITY_ANGLE_LIMIT_DEG) * (PI / 180.0);
    Ok(val1 < limit_rad && val2 < limit_rad)
}

/// The `SmBSplineCurve` part of `curve` (`SmTArray<SmBSplineCurve*>` elements: the
/// analytic curves derive from it upstream). Upstream hands the curve object itself to
/// `CreateSurfOfRevolution`, whose `GetOrCreateGwNurbPointer` runs a line's own
/// `MakeNurb`: a line's part comes with its NURB ([`Line::base_with_nurb`]), where a
/// two-point line has none yet.
fn bspline_part(curve: &Curve) -> Result<std::borrow::Cow<'_, BSplineCurve>> {
    match curve.kind() {
        CurveKind::BSpline(c) => Ok(std::borrow::Cow::Borrowed(c)),
        CurveKind::Line(c) => c.base_with_nurb(),
        CurveKind::Ellipse(c) => Ok(std::borrow::Cow::Borrowed(c.base())),
        CurveKind::Hyperbola(c) => Ok(std::borrow::Cow::Borrowed(c.base())),
        CurveKind::Parabola(c) => Ok(std::borrow::Cow::Borrowed(c.base())),
        _ => Err(SolidError::invalid_input(
            OP_REVOLUTION,
            "boundary curve is not an SmBSplineCurve",
        )),
    }
}

/// `sm_CreateSrfOfRevolution`: the surface of revolution filling the counter-clockwise
/// loop `curves` (end to end), when `curves[major]` is an arc (`IsArc` with 5 samples
/// and tolerance `tol_3d`) whose axis and angle span define the revolution. With four
/// curves the opposite curve must also be an arc on a colinear axis with an angle span
/// within 2 degrees. The curve before the major arc is revolved by 1.1 times the arc's
/// span; the curve after it must lie on the result (`SimpleCoincidenceChecker` within
/// `tol_3d`).
///
/// # Errors
///
/// [`BlendFailure::CornerPatchNotMade`] (`SM_ERR`) when the major or opposite curve is
/// not an arc ([`CornerPatchMiss::RevolutionMajorNotArc`],
/// [`CornerPatchMiss::RevolutionOppositeNotArc`]), the axes or spans differ
/// ([`CornerPatchMiss::RevolutionArcsDiffer`]), or the next curve does not lie on the
/// surface ([`CornerPatchMiss::RevolutionMissesOtherCurve`]);
/// [`SolidError::InvalidInput`] for an empty array, an index outside it (upstream reads
/// past the array) or a curve that is not an `SmBSplineCurve`; those of
/// `CreateSurfOfRevolution` and the coincidence check.
pub fn create_srf_of_revolution(
    k: &Kernel,
    curves: &[Curve],
    major: usize,
    tol_3d: f64,
) -> Result<Surface> {
    let total = curves.len();
    let out_of_range = || SolidError::invalid_input(OP_REVOLUTION, "curve index outside the array");
    let major_arc = curves.get(major).ok_or_else(out_of_range)?;

    // no work - can't make SurfOfRevolution when MajorArc is not an Arc
    let Some((frame, _rad, start_ang, end_ang)) = major_arc.is_arc(k, 5, tol_3d)? else {
        return Err(patch_miss(
            OP_REVOLUTION,
            CornerPatchMiss::RevolutionMajorNotArc,
        ));
    };
    let origin = frame.origin();
    let ref_z_axis = frame.z_axis();
    let mut angle_span = end_ang - start_ang;

    // when given exactly 4 curves - make sure OppositeCurve->AxisOfRevolution ==
    // MajorCurve->AxisOfRevolution and have similar ArcAngle lengths
    if total == 4 {
        let other_arc = curves.get((major + 2) % 4).ok_or_else(out_of_range)?;
        let Some((frame1, _rad1, start_ang1, end_ang1)) = other_arc.is_arc(k, 5, tol_3d)? else {
            return Err(patch_miss(
                OP_REVOLUTION,
                CornerPatchMiss::RevolutionOppositeNotArc,
            ));
        };
        let origin1 = frame1.origin();
        let ref_z_axis1 = frame1.z_axis();
        let angle_span1 = end_ang1 - start_ang1;

        // Quit: if two Arcs don't share Colinear AxesOfRotation and similar ArcAngle lengths
        if !ref_z_axis.is_colinear_with(ref_z_axis1, origin, origin1)
            || (angle_span - angle_span1).abs() > 2.0
        {
            return Err(patch_miss(
                OP_REVOLUTION,
                CornerPatchMiss::RevolutionArcsDiffer,
            ));
        }
    }

    // Increase angle span by 10% to make sure it's big enough
    angle_span *= 1.1;

    // Let SurfOfRevolution GenCurve = Curve CW from MajorArcCurve
    let gen_index = (major + total - 1)
        .checked_rem(total)
        .ok_or_else(out_of_range)?;
    let gen = curves.get(gen_index).ok_or_else(out_of_range)?;
    let gen_curve = bspline_part(gen)?;
    // (an SmLine generator: CreateSurfOfRevolution reads its line vector, and gives a
    // generator parallel to the axis an arc length sweep parameterisation)
    let gen_line_vector = match gen.kind() {
        CurveKind::Line(l) => Some(l.line_vector()),
        _ => None,
    };

    // Sweep GenCurve about MajorArcCurve AxisOfRevolution to make the fillet surface
    let surface = Surface::from(BSplineSurface::create_surf_of_revolution_with_line_vector(
        k,
        &gen_curve,
        gen_line_vector,
        origin,
        ref_z_axis,
        angle_span,
        false,
        None,
    )?);

    // let OtherCurve = Curve opposite to GenCurve
    let other_curve = curves.get((major + 1) % total).ok_or_else(out_of_range)?;

    // Check for OtherCurve/SurfOfRevolution coincidence
    let ivl = other_curve.natural_interval();
    let uv_domain = surface.natural_uv_domain_with_nurb(k)?;
    let found = surface.simple_coincidence_checker::<ObjectHandle>(
        k,
        &uv_domain,
        other_curve,
        &ivl,
        tol_3d,
        false,
        [None, None],
    )?;

    // when SurfOfRevolution is not coincident with OtherCurve - don't use it
    if found.is_none() {
        return Err(patch_miss(
            OP_REVOLUTION,
            CornerPatchMiss::RevolutionMissesOtherCurve,
        ));
    }
    Ok(surface)
}

/// `sm_CreatePlanarSurface`: the planar corner patch through `plane_pnts`. Three points
/// give an `SmPlane` through their centroid with normal `(p1 - p0) x (p2 - p0)` and the
/// STEP domain `[-d, d]^2`, `d = |p1 - p0| + |p2 - p0|` (status ignored); four give the
/// bilinear B-spline surface with corners `p0, p1, p2, p3` in order around it.
/// `tol_3d` is unused upstream.
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` (`Unitize`) for three collinear points;
/// [`CornerPatchMiss::PlanarPatchPointCount`] (`SM_ERR`) for any other point count ("Not
/// yet implemented"); those of `CreateBilinearSurface`.
pub fn create_planar_surface(k: &Kernel, plane_pnts: &[Point3], tol_3d: f64) -> Result<Surface> {
    let _ = tol_3d; // SM_REF1

    match plane_pnts {
        // when 3 points are given - we can always build an exactly interpolating plane
        [p0, p1, p2] => {
            // Make regular plane - centered on Point Centroid and oriented by given points
            let origin = (*p0 + *p1 + *p2) / 3.0;
            let x_axis = *p1 - *p0;
            let y_axis = *p2 - *p0;
            let z_axis = x_axis.cross(y_axis);

            // signal error for degenerate point set
            let z_axis = z_axis.unitize()?;

            // create infinite plane
            let mut plane = Surface::from(Plane::from_normal(origin, z_axis));

            // Adjust the newPlane->UVDomain to fit the given points (status ignored)
            let size = x_axis.length() + y_axis.length();
            let ext = Extent2d::from_points(Point2::new(-size, -size), Point2::new(size, size));
            // fork 66b02de passes this on (SER)
            plane.adjust_step_uv_domain(k, &ext)?;
            Ok(plane)
        }
        // Make NonRational Bilinear BSplineSurface interpolating given corners
        [p0, p1, p2, p3] => Ok(Surface::from(BSplineSurface::create_bilinear_surface(
            *p0, *p1, *p3, *p2,
        )?)),
        // other cases not yet implemented
        _ => Err(patch_miss(
            OP_PLANAR,
            CornerPatchMiss::PlanarPatchPointCount {
                points: plane_pnts.len(),
            },
        )),
    }
}

/// `sm_GetFilletRadius`: the radius and angle span (radians) of the circular arc
/// tangent to the two surfaces at `surf_pnt` / `surf_pnt2` with normals `surf_normal` /
/// `surf_normal2` (flipped when `offset_orientation > 0`): the counter-clockwise angle
/// between the normals about their cross product (folded to `PI - angle` above `PI`)
/// and `radius = |p2 - p1| / 2 / sin(angle / 2)`.
///
/// # Errors
///
/// None in practice (see the module docs on `CCWAngleBetween`).
pub fn fillet_radius(
    surf_pnt: Point3,
    surf_normal: Vec3,
    surf_pnt2: Point3,
    surf_normal2: Vec3,
    offset_orientation: f64,
) -> Result<(f64, f64)> {
    let (mut normal1, mut normal2) = (surf_normal, surf_normal2);
    if offset_orientation > 0.0 {
        normal1 = -normal1;
        normal2 = -normal2;
    }
    // Unitize status ignored
    let axis = normal1.cross(normal2).unitize_or_z();
    let mut ang_rad = axis.ccw_angle_between(normal1, normal2)?;
    if ang_rad > PI {
        ang_rad = PI - ang_rad;
    }
    let leng = surf_pnt.distance(surf_pnt2);
    let radius = leng / 2.0 / det::sin(ang_rad / 2.0);
    Ok((radius, ang_rad))
}

// ---- SmFilletCorner methods: data access, predicates and the small helpers ---------------

pub const OP_SOLVERS: &str = "blend::fillet_corner::p1::fillet_solvers";
pub const OP_REINIT: &str = "blend::fillet_corner::p1::re_initialize_corner_edges";
pub const OP_SQUEEZE: &str = "blend::fillet_corner::p1::squeeze_edge";
pub const OP_RAIL_RAIL: &str = "blend::fillet_corner::p1::test_rail_rail_interpolation_curve";
const OP_NX1: &str = "blend::fillet_corner::p1::check_nx1_degeneracy";

/// `SmFilletCorner_TYPE` (`TOPO_BASE_TYPE + 36`).
pub const FILLET_CORNER_TYPE: i64 = 16036;
/// `SmFilletCorner::GetTypeString` (`SM_COMMON`).
pub const FILLET_CORNER_TYPE_STRING: &str = "SmFilletCorner_TYPE";

/// `SmFilletNx1Corner::CheckNx1Degeneracy(pCornerVert, pFilEdgeuse)` (static): whether
/// the two side edge uses next to the filleted edge use at the corner vertex (its
/// clockwise neighbour and its radial's counter-clockwise neighbour; the mate of the
/// first when they coincide, the 2x1 case) have parallel face use normals at the
/// corner end of their edges (within `SM_EFF_ZERO_SQRT`).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] where upstream dereferences null (a missing neighbour,
/// radial, mate, vertex use or edge); those of the binormal evaluations
/// (`SmEdgeuse::EvaluateBinormal`, `SER`).
pub fn check_nx1_degeneracy(
    k: &Kernel,
    b: &mut Brep,
    corner_vert: VertexId,
    fil_edgeuse: EdgeuseId,
) -> Result<bool> {
    check_nx1_degeneracy_status(k, b, corner_vert, fil_edgeuse)?
}

/// [`check_nx1_degeneracy`] with the two outcomes upstream distinguishes: the outer
/// error is what the harness cannot run (a null dereference, a dangling id, an unported
/// callee), the inner one the status the routine returns through its `SmBoolean` when a
/// side edge use's binormal evaluation fails (`SER(pSideEU->EvaluateBinormal(..))`,
/// which `Create`'s `if (CheckNx1Degeneracy(...))` reads as true).
///
/// # Errors
///
/// As [`check_nx1_degeneracy`]'s guards.
pub fn check_nx1_degeneracy_status(
    k: &Kernel,
    b: &mut Brep,
    corner_vert: VertexId,
    fil_edgeuse: EdgeuseId,
) -> Result<Result<bool, SolidError>> {
    check_nx1_degeneracy_status_tol(k, b, corner_vert, fil_edgeuse, EFF_ZERO_SQRT)
}

/// [`check_nx1_degeneracy_status`] with an explicit angle tolerance `ang_tol_deg` (degrees)
/// for the side face normals' parallelism test: NURBS blend surfaces tangent to an adjacent
/// face can differ in normal by more than `EFF_ZERO_SQRT` (`1e-6` degrees) while still G1
/// within the kernel's angular tolerance.
///
/// # Errors
///
/// As [`check_nx1_degeneracy`]'s guards.
pub fn check_nx1_degeneracy_status_tol(
    k: &Kernel,
    b: &mut Brep,
    corner_vert: VertexId,
    fil_edgeuse: EdgeuseId,
    ang_tol_deg: f64,
) -> Result<Result<bool, SolidError>> {
    let null = || SolidError::invalid_input(OP_NX1, NULL_DEREF);
    // Get adjacent edgeuses of filleted edgeuse
    let side_eu1 = eu1::cw_edgeuse(b, fil_edgeuse)?.ok_or_else(null)?;
    let radial = eu1::radial(b, fil_edgeuse)?.ok_or_else(null)?;
    let mut side_eu2 = eu1::ccw_edgeuse(b, radial)?.ok_or_else(null)?;
    if side_eu1 == side_eu2 {
        // likely 2x1 case
        side_eu2 = eu1::mate(b, side_eu1)?.ok_or_else(null)?;
    }

    // the parameter of each side edge at the corner end
    let corner_param = |b: &Brep, eu: EdgeuseId| -> Result<f64> {
        let vu = eu1::vertexuse(b, eu)?.ok_or_else(null)?;
        let vert = b.vertexuse(vu)?.vertex;
        let e = eu1::edge(b, eu)?.ok_or_else(null)?;
        let ivl = edge::interval(b, e)?;
        let orientation = eu1::orientation(b, eu)?;
        let mut t = ivl.max();
        if (vert == Some(corner_vert) && orientation == OrientType::Same)
            || (vert != Some(corner_vert) && orientation == OrientType::Opposite)
        {
            t = ivl.min();
        }
        Ok(t)
    };
    let t1 = corner_param(b, side_eu1)?;
    let t2 = corner_param(b, side_eu2)?;
    let options = eu3::BinormalOptions::default();
    // SER(..): the evaluation's status is returned through the SmBoolean; a null
    // dereference, a dangling id or an unported callee inside it is not a status
    let binormal = |b: &mut Brep, eu: EdgeuseId, t: f64| -> Result<Result<Vec3, SolidError>> {
        match eu3::evaluate_binormal(k, b, eu, t, false, &options) {
            Ok(e) => Ok(Ok(e.face_normal)),
            Err(e)
                if matches!(
                    e,
                    SolidError::Unported { .. }
                        | SolidError::Cancelled { .. }
                        | SolidError::OutOfFuel { .. }
                        | SolidError::NotFound { .. }
                ) || e.is_not_certified() =>
            {
                Err(e)
            }
            Err(e)
                if matches!(
                    &e,
                    SolidError::InvalidInput { reason, .. }
                    | SolidError::PortInvariant { reason, .. } if *reason == NULL_DEREF
                ) =>
            {
                Err(e)
            }
            Err(e) => Ok(Err(e)),
        }
    };
    let faceuse_normal1 = match binormal(b, side_eu1, t1)? {
        Ok(n) => n,
        Err(e) => return Ok(Err(e)),
    };
    let faceuse_normal2 = match binormal(b, side_eu2, t2)? {
        Ok(n) => n,
        Err(e) => return Ok(Err(e)),
    };
    // Check if faceuse normals are parallel to each other. With
    // `fillet_knife_edge_rounds` (WR-570, fork b7ec55b) anti-parallel normals are a cusp
    // (the faces folded back on each other, a knife edge): the ball touches them back
    // from the vertex and the fillet ends there as at any other corner
    if k.fixes.fillet_knife_edge_rounds {
        // (`bAntiParallel` starts FALSE; `IsParallelTo` leaves it for a zero vector)
        let (parallel, anti) = faceuse_normal1.parallel_sense(faceuse_normal2, ang_tol_deg);
        return Ok(Ok(parallel && !anti.unwrap_or(false)));
    }
    Ok(Ok(
        faceuse_normal1.is_parallel_to(faceuse_normal2, ang_tol_deg)
    ))
}

// ---- SmFilletCorner methods: the corner geometry steps -----------------------------------

pub const OP_VERT_GEOM: &str = "blend::fillet_corner::p1::calc_corner_vert_geom";
pub const OP_EDGE_GEOM: &str = "blend::fillet_corner::p1::calc_corner_edge_geom";
pub const OP_DEGENERACY: &str = "blend::fillet_corner::p1::check_and_fix_degeneracy";
pub const OP_END_PATCH: &str = "blend::fillet_corner::p1::create_end_patch";

/// `CreateEndPatch`'s failure (`FILEXEC_CORNER_ERR(this, "Corner End Face Creation
/// Error")`, then `SM_ERR`): the corner's end face could not be made. One site for every
/// path that makes it (upstream's one face, the seam cap's two):
/// [`CornerPatchMiss::FaceNotMade`] (`SM_ERR`), with the error of the step that could not
/// make it kept as the cause (rule 6).
#[track_caller]
pub fn end_face_not_made(cause: SolidError) -> SolidError {
    Failure::new(
        OP_END_PATCH,
        BlendFailure::CornerPatchNotMade(CornerPatchMiss::FaceNotMade),
    )
    .caused_by(cause)
    .into_error()
}

/// The analytic surface (plane, cylinder, cone, sphere or torus) the face `face` carries, if
/// any: what [`end_patch_surface`] reads an End's patch on its extension as.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a face not in `target`.
pub fn analytic_surface_of_face(target: &Brep, face: FaceId) -> Result<Option<Surface>> {
    Ok(target
        .face(face)?
        .surface
        .as_ref()
        .filter(|s| AnalyticSupport::of(s).is_some())
        .cloned())
}

/// The points [`end_patch_surface`] takes along each boundary curve of an End's patch, less one.
const END_PATCH_SAMPLES: usize = 8;

/// Not upstream (tangency-labs/scx#79, SolidCraft ticket 7253): the surface of an End's patch,
/// `copy`, the copy of its face's surface or of that surface extended, the patch bounded by
/// `boundary`, the corner's edges' curves. An analytic face is extended by its own NURBS net
/// continued (`surface::extend::analytic`), a B-spline on the analytic whose added spans are
/// not the analytic's own parametrisation (a cone face that is part of a turn, continued round
/// its axis), so [`Surface::copy_and_add_analytics`] recognises no cone in it, and the patch, a
/// piece of the face's own cone, became a spline face beside it. Where the face's own analytic
/// surface `analytic`, over its own domain, holds every point of the boundary (sampled) within
/// `tol`, the corner's 3D tolerance, the patch lies on the face itself and is built on that
/// analytic, which takes the patch's edges' 3D curves as the copy does. A patch past the face
/// (on its continuation) keeps the copy: widened over it, the analytic would make the patch a
/// piece of the face's own surface beyond the face, which the merge after it does not settle.
/// Anything else is `copy` as it came.
///
/// # Errors
///
/// A cancelled or unported step of the search ([`settle_end_patch`]); any other error of it
/// leaves the copy.
pub fn end_patch_surface(
    k: &Kernel,
    analytic: Option<Surface>,
    copy: Surface,
    boundary: &[Curve],
    tol: f64,
) -> Result<Surface> {
    let (Some(analytic), SurfaceKind::BSpline(_)) = (analytic, copy.kind()) else {
        return Ok(copy);
    };
    let held = analytic_holding_patch(k, &analytic, &copy, boundary, tol);
    // a cancel the search met stops the blend, whatever the search made of it
    k.check_cancelled(OP_END_PATCH)?;
    settle_end_patch(held, copy)
}

/// The face's analytic `analytic`, a copy of it free of the face, where its own domain holds
/// every sampled point of `boundary` within `tol`, each also within `tol` of `copy`; `None`
/// where a point is not held ([`end_patch_surface`]).
///
/// # Errors
///
/// Those of the copy, the domains, the evaluations and the drops.
fn analytic_holding_patch(
    k: &Kernel,
    analytic: &Surface,
    copy: &Surface,
    boundary: &[Curve],
    tol: f64,
) -> Result<Option<Surface>> {
    let analytic = analytic.copy_and_add_analytics(k)?;
    let domain = copy.natural_uv_domain_with_nurb(k)?;
    let own = analytic.natural_uv_domain_with_nurb(k)?;
    let opts = DropPointOptions::default();
    for curve in boundary {
        let ivl = curve.natural_interval();
        for i in 0..=END_PATCH_SAMPLES {
            let p = curve.evaluate_point(k, ivl.evaluate(i as f64 / END_PATCH_SAMPLES as f64))?;
            let on_copy = copy.drop_point::<NoObject>(k, p, &domain, &opts)?;
            let on_face = analytic.drop_point::<NoObject>(k, p, &own, &opts)?;
            if !(on_copy.success && on_copy.gap <= tol && on_face.success && on_face.gap <= tol) {
                return Ok(None);
            }
        }
    }
    Ok(Some(analytic))
}

/// The End patch's surface from what [`analytic_holding_patch`] found, `held`: the analytic it
/// found, else `copy` (main's spline copy), also where it failed, so the analytic path never
/// turns a patch that builds into a refusal; a cancelled or unported search stops the blend.
///
/// # Errors
///
/// `held`'s error when it is a cancellation or an unported step.
pub fn settle_end_patch(held: Result<Option<Surface>>, copy: Surface) -> Result<Surface> {
    match held {
        Ok(Some(analytic)) => Ok(analytic),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Ok(None) | Err(_) => Ok(copy),
    }
}

/// A key for each entity of the scratch B-rep [`FilletCorner::end_patch_builds_on`] tries a face
/// on: its kind and index, in the callers' key range (one kind per million keys).
pub fn scratch_key_of(entity: EntityRef) -> ObjectRef {
    let (kind, index) = match entity {
        EntityRef::Face(f) => (1, f.index()),
        EntityRef::Edge(e) => (2, e.index()),
        EntityRef::Edgeuse(e) => (3, e.index()),
        EntityRef::Vertex(v) => (4, v.index()),
        EntityRef::Vertexuse(v) => (5, v.index()),
        EntityRef::Loop(l) => (6, l.index()),
        EntityRef::Loopuse(l) => (7, l.index()),
        EntityRef::Faceuse(f) => (8, f.index()),
        EntityRef::Shell(s) => (9, s.index()),
        EntityRef::Region(r) => (10, r.index()),
        EntityRef::Brep(_) => (11, 0),
    };
    ObjectRef {
        type_code: 0,
        key: crate::geom::attribute::ObjectKey(kind * 1_000_000 + u64::from(index)),
    }
}

/// Not upstream (tangency-labs/scx#79): the surface an End's patch is built on, of `copy`, the
/// copy of its face's (extended) surface main builds it on, and `on_face`, what
/// [`end_patch_surface`] made of it. Where that is not `copy` itself (the face's own analytic),
/// it is taken only where `builds` says the patch's face builds on it (a trial on a scratch
/// B-rep, [`FilletCorner::end_patch_builds_on`]); a face that does not build there is built on
/// `copy`, as main builds it, so the analytic never turns a patch that builds into a refusal.
///
/// # Errors
///
/// Those of `builds` that stop the blend (cancelled or unported).
pub fn end_patch_choice(
    copy: Surface,
    on_face: Surface,
    builds: impl FnOnce(&Surface) -> Result<bool>,
) -> Result<Surface> {
    if matches!(on_face.kind(), SurfaceKind::BSpline(_)) {
        return Ok(on_face);
    }
    match builds(&on_face) {
        Ok(true) => Ok(on_face),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Ok(false) | Err(_) => Ok(copy),
    }
}

/// Not upstream (#2488): an End's patch keeps its
/// definition ([`CornerDefinition::end`]): its support face's surface `support` (the face's
/// or its extension) and the patch's boundary, the corner's edges' curves; re-certified at
/// once ([`CornerDefinition::recertify`]: the net on its support).
///
/// # Errors
///
/// [`SolidError::invalid_input`] for an edge without a curve; `Unsupported` for a boundary
/// curve with no NURBS form; those of the definition and its re-certification.
pub fn keep_end_definition(
    k: &Kernel,
    pseudo: &Brep,
    edges: &[EdgeId],
    support: &Surface,
    net: &mut Surface,
) -> Result<()> {
    keep_end_definition_of(k, &edge_curves(pseudo, edges)?, support, net)
}

/// The curves of `edges`, an End's patch's boundary.
///
/// # Errors
///
/// [`SolidError::invalid_input`] for an edge without a curve.
pub fn edge_curves(pseudo: &Brep, edges: &[EdgeId]) -> Result<Vec<Curve>> {
    let mut boundary = Vec::new();
    for &e in edges {
        let curve = pseudo
            .edge(e)?
            .curve
            .as_ref()
            .ok_or_else(|| SolidError::invalid_input(OP_END_PATCH, NULL_DEREF))?;
        boundary.push(curve.clone());
    }
    Ok(boundary)
}

/// [`keep_end_definition`] of a patch bounded by `curves` (not upstream, #10876: a part of a
/// cap across the cliff's tangent seam, whose sides are not all the corner's edges).
///
/// # Errors
///
/// As [`keep_end_definition`].
pub fn keep_end_definition_of(
    k: &Kernel,
    curves: &[Curve],
    support: &Surface,
    net: &mut Surface,
) -> Result<()> {
    let boundary = curves
        .iter()
        .map(|curve| nurbs_curve(curve).cloned())
        .collect::<Result<Vec<_>>>()?;
    let definition = CornerDefinition::end(k, support, boundary)?;
    definition.recertify(k, net)?;
    net.set_corner_definition(definition);
    Ok(())
}

/// The NURBS form of a curve that is one or is based on one (a line, conic or B-spline).
///
/// # Errors
///
/// `Unsupported` for a curve of another kind.
pub fn nurbs_curve(c: &Curve) -> Result<&BSplineCurve> {
    match c.kind() {
        CurveKind::BSpline(b) => Ok(b),
        CurveKind::Line(l) => Ok(l.base()),
        CurveKind::Ellipse(e) => Ok(e.base()),
        CurveKind::Hyperbola(h) => Ok(h.base()),
        CurveKind::Parabola(p) => Ok(p.base()),
        _ => Err(SolidError::Unsupported {
            operation: OP_END_PATCH,
            reason: "a corner's boundary curve has no NURBS form",
        }),
    }
}
pub const OP_MAKE_FACE: &str = "blend::fillet_corner::p1::make_face_brep";
pub const OP_CONST_RAD: &str = "blend::fillet_corner::p1::make_constant_radius_fillet";
pub const OP_INSERT: &str = "blend::fillet_corner::p1::insert_intersection_topology";

/// The use of a corner's vertex on `face` that its blended edge `edge` runs into or out
/// of. A face with more than one use of the vertex (a periodic face whose seam ends there)
/// has a uv point for each side of its seam, and the blend's rail ends on its own edge's
/// side; the face's first use is the fallback.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn vertexuse_of_edge_on_face(
    b: &Brep,
    vus: &[VertexuseId],
    face: FaceId,
    edge: Option<EdgeId>,
) -> Result<Option<VertexuseId>> {
    let mut first = None;
    let mut beside = None;
    for &vu in vus {
        let Some(fu) = vertexuse::faceuse(b, vu)? else {
            continue;
        };
        if eu1::faceuse_face(b, fu)? != Some(face) {
            continue;
        }
        first = first.or(Some(vu));
        let (Some(edge), Some(eu)) = (edge, eu1::vertexuse_edgeuse(b, vu)?) else {
            continue;
        };
        if eu1::edge(b, eu)? == Some(edge) {
            return Ok(Some(vu));
        }
        if beside.is_none() {
            for neighbour in [eu1::cw_edgeuse(b, eu)?, eu1::ccw_edgeuse(b, eu)?]
                .into_iter()
                .flatten()
            {
                if eu1::edge(b, neighbour)? == Some(edge) {
                    beside = Some(vu);
                }
            }
        }
    }
    Ok(beside.or(first))
}

/// `pFrom->Remove(pVU); pTo->PostInsert(pVU)` for a vertex use of the pseudo B-rep; the
/// edge record's vertex ends (derived from the vertex uses upstream) follow.
pub fn move_vertexuse(
    pseudo: &mut FilletBrep,
    vu: VertexuseId,
    from: VertexId,
    to: VertexId,
) -> Result<()> {
    let b = pseudo.brep_mut();
    b.vertex_mut(from)?.vertexuses.retain(|&x| x != vu);
    b.vertexuse_mut(vu)?.vertex = Some(to);
    b.vertex_mut(to)?.vertexuses.push(vu);
    if let Some(e) =
        eu1::vertexuse_edgeuse(b, vu)?.and_then(|eu| b.edgeuse(eu).ok().and_then(|r| r.edge))
    {
        for end in &mut b.edge_mut(e)?.vertices {
            if *end == from {
                *end = to;
            }
        }
    }
    Ok(())
}

/// `MakeFaceBrep`'s loop orientation: `SM_OT_OPPOSITE` when the surface normal at the
/// first projection of `pnt` (`GlobalPointSolve`, `SM_SO_MINIMIZE`, `SM_EFF_ZERO`, all
/// solutions) points against `patch_normal`, else `SM_OT_SAME`.
pub fn loop_orientation(
    k: &Kernel,
    surface: &Surface,
    pnt: Point3,
    patch_normal: Vec3,
    op: &'static str,
) -> Result<OrientType> {
    let uv_domain = surface.natural_uv_domain_with_nurb(k)?;
    let solutions = surface.global_point_solve::<ObjectHandle>(
        k,
        None,
        &uv_domain,
        SolverOperation::Minimize,
        pnt,
        EFF_ZERO,
        None,
        SolutionRequested::All,
    )?;
    let first = solutions
        .as_slice()
        .first()
        // != 1?
        .ok_or_else(|| patch_miss(op, CornerPatchMiss::OrientationPointOffSurface))?;
    let uv = Point2::new(first.start.param(0)?, first.start.param(1)?);

    // get Surface Normal at vertex location
    let surf_normal = surface
        .evaluate_normal(k, uv, Side::Left, Side::Left)?
        .unitize_or_z();

    // when SurfaceNormal and PatchNormal are aligned eLoopOrient = SM_OT_SAME
    Ok(if surf_normal.dot(patch_normal) < -EFF_ZERO {
        OrientType::Opposite
    } else {
        OrientType::Same
    })
}

/// `error`, a failure this module builds in place of a routine's error, keeping `cause`,
/// that routine's error (guide rule 6, #13790). Its operation, reason and status stay
/// `error`'s.
///
/// **An `error` that is not a [`SolidError::Failed`] is returned as it is and `cause` is
/// dropped**: only the record of a `Failed` holds a cause. No information is lost today:
/// every caller passes a failure built with [`Failure`], which is always a `Failed`
/// ([`re_solved`] at the two corner conversions, their `ReSolveFailed` patch misses;
/// the fillet executive's stage failures and the session's fillet body not built, a step of
/// the executive failing).
/// A new caller must pass a `Failed` too.
pub fn keeping_cause(error: SolidError, cause: SolidError) -> SolidError {
    match error {
        SolidError::Failed(failure) => (*failure).caused_by(cause).into_error(),
        other => other,
    }
}

/// The result of a corner conversion's re-solve (`ReCalcFilletGeom`, whose failure means
/// the corner cannot be converted): an unported call, a cancellation or a certificate past
/// its work budget ([`SolidError::is_unported_or_cancelled`]) passes on as it is; any other
/// error becomes `unable()`, the conversion's own failure, keeping the re-solve's error as
/// its cause ([`keeping_cause`]).
///
/// # Errors
/// As above.
pub fn re_solved(result: Result<()>, unable: impl FnOnce() -> SolidError) -> Result<()> {
    match result {
        Ok(()) => Ok(()),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(e) => Err(keeping_cause(unable(), e)),
    }
}

/// What [`FilletCorner::drop_end_rib`] did with an Nx1 corner's end rib.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EndRibDrop {
    /// The end rib stays.
    Kept,
    /// The end rib was deleted; the executive does a global merge (WR-303).
    GlobalMerge,
    /// The end rib was deleted in a cliff overflow and the fillet left uncut there,
    /// noted as an open end (the executive's `NoteOpenEnd`, WR-631).
    OpenEnd,
}
