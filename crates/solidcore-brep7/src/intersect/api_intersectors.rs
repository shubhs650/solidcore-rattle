// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::api_intersectors` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::intersect::api_intersectors::*;
pub(crate) use ::solidcore_geometry10::intersect::api_intersectors::*;
pub(crate) use ::solidcore_brep4::intersect::api_intersectors::*;

use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR};
use crate::eval::Frame;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::solution_array::{
    ObjectKind, SolutionArray, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::{zone_tol3d, USE_DEFAULT};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_intersector::p1::SurfaceIntersector;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::query::brep::{BrepFaceServices, CurveFaceObject, CurveFaceServices, FaceCaches};
use crate::query::face::p1::{point_3d_classify_at, Point3dClassifyOptions};
use crate::surface::plane::Plane;
use crate::surface::surface::{Surface, SurfaceIntersection, SurfaceKind, TsectCurveType};
use crate::surface::surface_cache::face_context::FaceQueries;
use crate::topology::brep::planar_section::{
    create_planar_section_curves, PlanarSectionOptions, SectionOutputs,
};
use crate::topology::brep_cache::CacheObject;
use crate::topology::face::p3::{face_intersect_breps, FaceBreps, FaceIntersectOptions};
use crate::topology::Brep;
use crate::topology::FaceId;
use crate::EntityRef;

/// `SmApiIntersectFaces`: the 3D curves (and, with `want_points`, the single points)
/// where `face1` meets `face2` (`SmFace::FaceIntersect` at the first face's tolerance
/// and an angle tolerance of 20 degrees). No intersection is a success.
///
/// # Errors
///
/// Those of the face intersection (upstream then deletes the partial outputs).
pub fn intersect_faces(
    k: &Kernel,
    bodies: FaceBodies<'_>,
    face1: FaceId,
    face2: FaceId,
    want_points: bool,
) -> Result<Intersections> {
    let breps = match bodies {
        FaceBodies::One(b) => FaceBreps::One(b),
        FaceBodies::Two(b, other) => FaceBreps::Two(b, other),
    };
    let tol = match &breps {
        FaceBreps::One(b) | FaceBreps::Two(b, _) => crate::topology::face::p2::tolerance(b, face1)?,
    };
    let out = face_intersect_breps(
        k,
        breps,
        face1,
        face2,
        tol,
        ANGLE_TOLERANCE_DEG,
        &FaceIntersectOptions {
            want_points,
            ..FaceIntersectOptions::default()
        },
    )?;
    Ok(Intersections {
        curves: out.curves_3d,
        points: out.points_3d,
    })
}

/// [`intersect_faces`] of `face1` of `brep1` and `face2` of `brep2`, B-reps it only reads:
/// it intersects the faces on trial copies of them
/// (`Brep::clone_for_trial_keeping_definitions`: the same ids, owners and geometry, each
/// face surface with a cache slot of its own), so the UV trim curves, gap caches, trimmed
/// surface caches and tolerances the intersection makes or raises stay on the copies. The
/// same B-rep passed twice ([`core::ptr::eq`]) is one copy ([`FaceBodies::One`]), as
/// [`intersect_faces`] takes it. What the copies share with the B-reps is only caches of
/// values they give alike: the edge curves' memos, the cache slots of nested surfaces (an
/// offset's or a STEP surface's base) and of edge curves' surfaces.
///
/// # Errors
///
/// Those of `Brep::clone_for_trial_keeping_definitions` (a trimmed surface cache in use,
/// geometry nested too deeply); those of [`intersect_faces`] on the copies, as on the
/// B-reps (a face not of its B-rep: `NotFound`).
pub fn intersect_faces_read_only(
    k: &Kernel,
    brep1: &Brep,
    face1: FaceId,
    brep2: &Brep,
    face2: FaceId,
    want_points: bool,
) -> Result<Intersections> {
    let mut copy1 = brep1.clone_for_trial_keeping_definitions()?;
    if core::ptr::eq(core::ptr::from_ref(brep1), core::ptr::from_ref(brep2)) {
        return intersect_faces(k, FaceBodies::One(&mut copy1), face1, face2, want_points);
    }
    let mut copy2 = brep2.clone_for_trial_keeping_definitions()?;
    intersect_faces(
        k,
        FaceBodies::Two(&mut copy1, &mut copy2),
        face1,
        face2,
        want_points,
    )
}

/// `SmApiIntersectBreps`: the 3D curves (and, with `want_points`, the singular
/// points) where the faces of the two B-reps meet (`SmBrep::BrepIntersect` at the first
/// B-rep's tolerance and an angle tolerance of 20 degrees), with the status. On a failed
/// face pair the outputs are those the earlier pairs left, as upstream leaves them in
/// the caller's arrays.
///
/// # Errors
///
/// In the status: `SM_ERR` when there is neither a curve nor (asked for) a point; those
/// of the B-rep intersection.
pub fn intersect_breps(
    k: &Kernel,
    breps: BrepOperands<'_>,
    want_points: bool,
) -> (Intersections, Result<()>) {
    let (curves, points, status) = match breps {
        BrepOperands::Same(b) => {
            let tol = b.tolerance();
            crate::topology::brep::p1::brep_intersect_self_with_partial(
                k,
                b,
                tol,
                ANGLE_TOLERANCE_DEG,
                want_points,
            )
        }
        BrepOperands::Two(b, other) => {
            let tol = b.tolerance();
            crate::topology::brep::p1::brep_intersect_mut_with_partial(
                k,
                b,
                other,
                tol,
                ANGLE_TOLERANCE_DEG,
                want_points,
            )
        }
    };
    // check result
    let status = status.and_then(|()| {
        if curves.is_empty() && points.as_ref().is_none_or(Vec::is_empty) {
            Err(SolidError::intersect(
                OP_BREPS,
                IntersectFailure::NoIntersection,
            ))
        } else {
            Ok(())
        }
    });
    (Intersections { curves, points }, status)
}

/// `SmApiIntersectBrepWithPlane`: the section curves of `b` by the infinite plane
/// through `plane_point` with normal `plane_normal` (any length; it is unitized):
/// `SmBrep::CreatePlanarSectionCurves` with the default tolerances, 3D curves only.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] (`SM_ERR_INVALID_INPUT`) for a zero normal; those of
/// [`create_planar_section_curves`].
pub fn intersect_brep_with_plane(
    k: &Kernel,
    b: &mut Brep,
    plane_point: Point3,
    plane_normal: Vec3,
) -> Result<Vec<Curve>> {
    let unit_normal = plane_normal
        .unitize()
        .map_err(|_| SolidError::invalid_input(OP, "zero plane normal"))?;

    // The kernel resets the array it is given, so collect into a local one (the caller
    // appends it, keeping any curves already in its array).
    let section = create_planar_section_curves(
        k,
        b,
        plane_point,
        unit_normal,
        &PlanarSectionOptions {
            outputs: SectionOutputs {
                curves_3d: true,
                ..SectionOutputs::default()
            },
            ..PlanarSectionOptions::default()
        },
    )?;
    Ok(section.curves_3d.unwrap_or_default())
}
