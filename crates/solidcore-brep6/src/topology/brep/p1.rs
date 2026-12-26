// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::brep::p1::*;
pub(crate) use ::solidcore_geometry6::topology::brep::p1::*;
pub(crate) use ::solidcore_brep1::topology::brep::p1::*;
pub(crate) use ::solidcore_brep2::topology::brep::p1::*;
pub(crate) use ::solidcore_brep3::topology::brep::p1::*;
pub(crate) use ::solidcore_brep5::topology::brep::p1::*;
use crate::methods::*;

use std::collections::BTreeMap;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::{SideOpen, TopologyFailure};
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_INVALID_INPUT,
    SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::sag_is_kind_of;
use crate::geom::attribute::{AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::context::{with_mark_lock, MarkType, ALL_MARKS};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::heal::face_props::{HealerOpType, LoopObject};
use crate::heal::heal_data::p1::HealBrepTargets;
use crate::heal::heal_data::p2::HealData;
use crate::intersect::point_class::{ClassObject, ClassObjectKind};
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType};
use crate::nurbs::knots::Side;
use crate::query::brep::BrepFaceServices;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::p2::{BlendEndType, CurvatureType, DerivSurfDefinition};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{self, AttributeFilter};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse;
use crate::topology::proto_topology::p1::CopyBrepMap;
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::{
    Brep, BrepEdit, EdgeId, EdgeuseId, FaceId, LoopId, RegionId, ShellId, VertexId, VertexuseId,
};

// `SmBoolean` `TRUE` / `FALSE`.
use crate::error::SM_FALSE as FALSE;
use crate::error::SM_TRUE as TRUE;

// ---- B-rep intersection (SmBrep::BrepIntersect) -----------------------------------------

/// `BrepIntersect`: intersects every face of this B-rep with every face of `other`
/// (`SmFace::FaceIntersect`) and returns the 3D curves (duplicates removed) and, when
/// `want_points`, the singular points. The two distinct B-reps are lent mutably, as
/// upstream's faces reach theirs: the faces' trimmed surface caches and UV trim curves
/// are made, and the curves and touching points classified, on their owning B-reps.
/// Wire edges and shell vertices are not handled. Use [`brep_intersect_self`] when
/// both operands are the same B-rep.
///
/// # Errors
///
/// Those of face enumeration, `SmFace::FaceIntersect` and duplicate-curve removal.
pub fn brep_intersect_mut(
    k: &Kernel,
    b: &mut Brep,
    other: &mut Brep,
    approx_tol_3d: f64,
    crv_angle_tolerance_deg: f64,
    want_points: bool,
) -> Result<(Vec<Curve>, Option<Vec<Point3>>)> {
    let (curves, points, status) = brep_intersect_mut_with_partial(
        k,
        b,
        other,
        approx_tol_3d,
        crv_angle_tolerance_deg,
        want_points,
    );
    status?;
    Ok((curves, points))
}

/// [`brep_intersect_mut`] for a caller that reads the outputs whatever the call returned
/// (`SmApiIntersectBreps`): the curves and points with the status. On a failed face pair
/// they are those the earlier pairs accumulated (duplicates not removed yet), as
/// upstream's `SER` leaves them in the caller's arrays.
pub fn brep_intersect_mut_with_partial(
    k: &Kernel,
    b: &mut Brep,
    other: &mut Brep,
    approx_tol_3d: f64,
    crv_angle_tolerance_deg: f64,
    want_points: bool,
) -> (Vec<Curve>, Option<Vec<Point3>>, Result<()>) {
    let faces_of = |b: &Brep, other: &Brep| -> Result<(Vec<FaceId>, Vec<FaceId>)> {
        Ok((faces(b, None)?, faces(other, None)?))
    };
    let (this_faces, other_faces) = match faces_of(&*b, &*other) {
        Ok(f) => f,
        Err(e) => return (Vec::new(), want_points.then(Vec::new), Err(e)),
    };
    brep_intersect_faces(
        k,
        &this_faces,
        &other_faces,
        want_points,
        |this_face, other_face| {
            let options = crate::topology::face::p3::FaceIntersectOptions {
                want_points: true,
                ..Default::default()
            };
            let out = crate::topology::face::p3::face_intersect_breps(
                k,
                crate::topology::face::p3::FaceBreps::Two(&mut *b, &mut *other),
                this_face,
                other_face,
                approx_tol_3d,
                crv_angle_tolerance_deg,
                &options,
            )?;
            Ok((
                out.curves_3d.into_iter().map(Some).collect(),
                out.points_3d.unwrap_or_default(),
            ))
        },
    )
}

/// [`brep_intersect_mut`] of a B-rep with itself (`brep->BrepIntersect(ctx, brep, ..)`),
/// the B-rep lent mutably: each face's surface reaches its face, so the faces' trimmed
/// caches (and their UV trim curves) are made on it as upstream's
/// `smsurf_GetSurfaceCache` does.
///
/// # Errors
///
/// As [`brep_intersect_mut`].
pub fn brep_intersect_self(
    k: &Kernel,
    b: &mut Brep,
    approx_tol_3d: f64,
    crv_angle_tolerance_deg: f64,
    want_points: bool,
) -> Result<(Vec<Curve>, Option<Vec<Point3>>)> {
    let (curves, points, status) =
        brep_intersect_self_with_partial(k, b, approx_tol_3d, crv_angle_tolerance_deg, want_points);
    status?;
    Ok((curves, points))
}

/// [`brep_intersect_self`] with the partial outputs of a failed call, as
/// [`brep_intersect_mut_with_partial`].
pub fn brep_intersect_self_with_partial(
    k: &Kernel,
    b: &mut Brep,
    approx_tol_3d: f64,
    crv_angle_tolerance_deg: f64,
    want_points: bool,
) -> (Vec<Curve>, Option<Vec<Point3>>, Result<()>) {
    let this_faces = match faces(b, None) {
        Ok(f) => f,
        Err(e) => return (Vec::new(), want_points.then(Vec::new), Err(e)),
    };
    brep_intersect_faces(
        k,
        &this_faces,
        &this_faces,
        want_points,
        |this_face, other_face| {
            let options = crate::topology::face::p3::FaceIntersectOptions {
                want_points: true,
                ..Default::default()
            };
            let out = crate::topology::face::p3::face_intersect_breps(
                k,
                crate::topology::face::p3::FaceBreps::One(&mut *b),
                this_face,
                other_face,
                approx_tol_3d,
                crv_angle_tolerance_deg,
                &options,
            )?;
            Ok((
                out.curves_3d.into_iter().map(Some).collect(),
                out.points_3d.unwrap_or_default(),
            ))
        },
    )
}

/// `CreateParallelProjectionCurves`: projects `curve` along `projection_vector` onto
/// every face (or `subset_faces`) of the B-rep (`SmSurface::CreateParallelProjectionCurves`
/// over the face's UV domain, then `SmFace::CreateCurvesByTrimming`), collecting the
/// outputs asked for in `opts`. `curve` is one of the `SmBSplineCurve` classes.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a face without surface (upstream dereferences
/// it); those of the projection and the trimming (upstream deletes the curves made so
/// far on failure; here they are dropped with the error).
pub fn create_parallel_projection_curves(
    k: &Kernel,
    b: &mut Brep,
    curve: &Curve,
    projection_vector: Vec3,
    opts: &ParallelProjectionOptions<'_>,
) -> Result<ParallelProjectionCurves> {
    let mut out = ParallelProjectionCurves {
        curves_3d: opts.want_3d.then(Vec::new),
        uv_curves: opts.want_uv.then(Vec::new),
        faces_of_uv_curves: opts.want_faces.then(Vec::new),
    };

    let face_list: Vec<FaceId> = match opts.subset_faces {
        Some(s) => s.to_vec(),
        None => faces(b, None)?,
    };

    for face in face_list {
        let uv_domain = face2::uv_domain(b, face)?;
        // pFace->GetSurface()->CreateParallelProjectionCurves(..): the surface reaches
        // its face's cache (smsurf_GetSurfaceCache) through the B-rep, lent to the
        // projection's live view
        let query = crate::query::brep::BrepQuery::of_brep(b);
        let identity = query.effective_identity();
        let (curves_3d, uv_curves) = {
            use crate::intersect::topology_solver::p1::TopologyObjects;
            let live = crate::query::brep::LiveBrepObjects::new(b, &identity, None)?;
            let surface = live.surface(CacheObject::Surface(face))?;
            let mut context = live
                .surface_solve_context()
                .ok_or_else(|| null("CreateParallelProjectionCurves: no surface context"))?;
            surface.create_parallel_projection_curves_with_context(
                k,
                &uv_domain,
                curve,
                projection_vector,
                opts.projection_distance,
                opts.approx_tol_3d,
                opts.angle_tol_radians,
                &mut *context,
                Some(CacheObject::Surface(face)),
            )?
        };
        let curves_3d: Vec<Option<Curve>> = curves_3d.into_iter().map(Some).collect();

        let trimmed = face2::create_curves_by_trimming(
            k,
            b,
            face,
            opts.approx_tol_3d,
            Some(&curves_3d),
            Some(&uv_curves),
            true,
            true,
        )?;
        let trim_3d = trimmed.curves_3d.unwrap_or_default();
        let trim_uv = trimmed.uv_curves.unwrap_or_default();

        if let Some(fs) = out.faces_of_uv_curves.as_mut() {
            for _ in 0..trim_uv.len() {
                fs.push(face);
            }
        }
        if let Some(c) = out.curves_3d.as_mut() {
            c.extend(trim_3d);
        }
        if let Some(c) = out.uv_curves.as_mut() {
            c.extend(trim_uv);
        }
    } // for each Face

    Ok(out)
}
