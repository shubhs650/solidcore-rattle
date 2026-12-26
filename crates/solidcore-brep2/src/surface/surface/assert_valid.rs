// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::assert_valid` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::surface::surface::assert_valid::*;
pub(crate) use ::solidcore_geometry5::surface::surface::assert_valid::*;
pub(crate) use ::solidcore_geometry7::surface::surface::assert_valid::*;
pub(crate) use ::solidcore_geometry10::surface::surface::assert_valid::*;
pub(crate) use ::solidcore_intersect::surface::surface::assert_valid::*;
use crate::methods::*;

use crate::math::det;
use std::borrow::Cow;
use std::collections::BTreeSet;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::TANGENT_FIELD_TYPE;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::{Curve, CurveKind, CurvePropertyType};
use crate::error::nurbs::NurbsFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::a_object;
use crate::geom::assert_array::labels::{
    AXIS2_PLACEMENT_TYPE, B_SPLINE_SURFACE_TYPE, CONE_TYPE, CRV_ON_SURF_TYPE, CYLINDER_TYPE,
    FACE_TYPE, OFFSET_SURFACE_TYPE, PLANE_TYPE, SPHERE_TYPE, SRF_IN_VOLUME_TYPE, SURFACE_TYPE,
    SURF_OF_EXTRUSION_TYPE, SURF_OF_REVOLUTION_TYPE, TORUS_TYPE, TORUS_WITH_SPINDLE_APEX,
};
use crate::geom::assert_array::{
    assert_label_list, AssertArray, AssertReport, AssertReportLabel, ObjectKey, ReportSpec,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_point_distance, plane_point_distance};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{OperandObject, SolutionType};
use crate::geom::tol::{
    approx_tol3d, approx_tol_3d, are_same, are_same_to_tol, is_degenerate_curve, is_zero,
    is_zero_to_tol, tol3d, xsect_tol_3d_from_zones, zone_tol_3d, zone_tol_3d_of_curve,
    SmallTopoType, ANG_TOL_DEG, ZONE_TOL_3D,
};
use crate::geom::vector3d::asin as sm_asin;
use crate::kernel::Kernel;
use crate::math::{
    max2, min2, rad_to_deg, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_RAD,
    EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::ControlPointNet;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::{KnotVector, Side};
use crate::nurbs::math::{gamma, UNIT};
use crate::surface::cone::Cone;
use crate::surface::plane::Plane;
use crate::surface::sphere::Sphere;
use crate::surface::surf_of_extrusion::{CurveOrientType, SurfOfExtrusion};
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::torus::Torus;

use crate::topology::brep_cache::CacheObject;

use super::p1::SurfaceSolveContext;
use super::p2::{CURVE_BOUNDED_SURFACE_TYPE, MAX_GEOMETRY_NESTING};
use super::{Surface, SurfaceKind};

pub mod wrapped;

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInBrep2Part2: Sized {
    fn assert_valid(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level: u8,
        key: ObjectKey,
    ) -> Result<bool>;
    fn assert_valid_with_keys(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level: u8,
        key: ObjectKey,
        contained_key: &mut dyn FnMut(u64) -> Result<ObjectKey>,
    ) -> Result<bool>;
    fn assert_valid_with_face_context(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level: u8,
        key: ObjectKey,
        contained_key: &mut dyn FnMut(u64) -> Result<ObjectKey>,
        context: &mut dyn SurfaceSolveContext<CacheObject>,
        handle: CacheObject,
    ) -> Result<bool>;
    fn assert_valid_with_walk<'a>(
        &self,
        k: &Kernel,
        list: Option<&'a mut AssertArray>,
        level: u8,
        key: ObjectKey,
        walk: &mut ContainedChecks<'_>,
        face: Option<FaceSolve<'a>>,
    ) -> Result<bool>;
}

impl SurfaceInBrep2Part2 for Surface {
    /// `AssertValid` (virtual, `SM_NO_WALK`; the walk argument is unused by every
    /// surface): the checks of this surface's class and, unless `level` is
    /// [`LEVEL_GIVEN`], of its base classes, reporting failures about the surface
    /// `key` into `list`. Returns `true` when every test that ran passed.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] for the surface kinds with their own unported check
    /// (curve bounded) and from callees; the
    /// errors of the evaluations and queries the tests run (statuses upstream
    /// ignores); [`SolidError::InvalidInput`] where upstream's behaviour is undefined
    /// (see the module docs).
    /// For a compound surface, contained keys are `key + ordinal` (wrapping),
    /// in traversal order. Reserve that range when accumulating independent checks,
    /// or use [`Surface::assert_valid_with_keys`] with the caller's identity map.
    fn assert_valid(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level: u8,
        key: ObjectKey,
    ) -> Result<bool> {
        self.assert_valid_with_keys(k, list, level, key, &mut |ordinal| {
            Ok(ObjectKey(key.0.wrapping_add(ordinal)))
        })
    }

    /// Runs [`Surface::assert_valid`] with identities for contained geometry.
    ///
    /// `contained_key` receives each contained object's one-based traversal ordinal.
    /// It must return a distinct key for each ordinal, separate from `key` and the
    /// keys of other objects in the accumulating report list. Repeated checks of
    /// the same surface should resolve an ordinal to the same key. A curve's
    /// embedded polar converter also reserves an ordinal.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::assert_valid`], the key callback, or `InvalidInput` for
    /// a repeated contained key or input-driven validity nesting deeper than 32.
    fn assert_valid_with_keys(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level: u8,
        key: ObjectKey,
        contained_key: &mut dyn FnMut(u64) -> Result<ObjectKey>,
    ) -> Result<bool> {
        let mut walk = ContainedChecks {
            allocate: contained_key,
            root: key,
            assigned: BTreeSet::new(),
            ordinal: 0,
            depth: 0,
        };
        self.assert_valid_with_walk(k, list, level, key, &mut walk, None)
    }

    /// [`Surface::assert_valid_with_keys`] of a face's surface: the solves of the
    /// checks (`SmOffsetSurface` test 2's self-intersection) build their caches
    /// through `context`, in which `handle` names this surface, so they reach the
    /// face that owns it (upstream's `GetFace()`).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::assert_valid_with_keys`] and of the context's cache
    /// preparation.
    fn assert_valid_with_face_context(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level: u8,
        key: ObjectKey,
        contained_key: &mut dyn FnMut(u64) -> Result<ObjectKey>,
        context: &mut dyn SurfaceSolveContext<CacheObject>,
        handle: CacheObject,
    ) -> Result<bool> {
        let mut walk = ContainedChecks {
            allocate: contained_key,
            root: key,
            assigned: BTreeSet::new(),
            ordinal: 0,
            depth: 0,
        };
        self.assert_valid_with_walk(k, list, level, key, &mut walk, Some((context, handle)))
    }

    fn assert_valid_with_walk<'a>(
        &self,
        k: &Kernel,
        list: Option<&'a mut AssertArray>,
        level: u8,
        key: ObjectKey,
        walk: &mut ContainedChecks<'_>,
        face: Option<FaceSolve<'a>>,
    ) -> Result<bool> {
        if walk.depth > MAX_GEOMETRY_NESTING {
            return Err(invalid("contained surface validity nesting exceeds 32"));
        }
        let mut r = Reporter {
            list,
            key,
            level,
            class_string: self.class_string(),
            face,
        };
        match self.kind() {
            SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_) => b_spline_surface_assert_valid(k, self, &mut r),
            SurfaceKind::Plane(_) => plane_assert_valid(k, self, &mut r),
            SurfaceKind::Cone(c) if c.is_cylinder_class() => cylinder_assert_valid(k, self, &mut r),
            SurfaceKind::Cone(_) => cone_assert_valid(k, self, &mut r),
            SurfaceKind::Sphere(_) => sphere_assert_valid(k, self, &mut r),
            SurfaceKind::Torus(_) => torus_assert_valid(k, self, &mut r),
            SurfaceKind::SurfOfRevolution(_) => surf_of_revolution_assert_valid(k, self, &mut r),
            SurfaceKind::Step(_) => surface_assert_valid(k, self, &mut r),
            SurfaceKind::CurveBounded(_) => {
                curve_bounded_surface_assert_valid(k, self, &mut r, walk)
            }
            SurfaceKind::SrfInVolume(_) => wrapped::srf_in_volume_assert_valid(k, self, &mut r),
            SurfaceKind::OffsetSurface(_) => wrapped::offset_surface_assert_valid(k, self, &mut r),
            SurfaceKind::SurfOfExtrusion(_) => surf_of_extrusion_assert_valid(k, self, &mut r),
        }
    }
}

/// `SmCurveBoundedSurface::AssertValid`, retaining the order of the contained
/// checks and the separate context reports. Its declared label table is not used
/// by upstream's global label dispatcher; `Reporter` uses the same default table.
fn curve_bounded_surface_assert_valid(
    k: &Kernel,
    s: &Surface,
    r: &mut Reporter<'_>,
    walk: &mut ContainedChecks<'_>,
) -> Result<bool> {
    let SurfaceKind::CurveBounded(bounded) = s.kind() else {
        return Err(invalid(
            "curve-bounded validity requires a curve-bounded surface",
        ));
    };
    let mut rtn = if r.bases() {
        surface_assert_valid(k, s, r)?
    } else {
        true
    };

    let basis_key = walk.key()?;
    let depth = walk.depth;
    walk.depth = depth + 1;
    let basis_result = bounded.basis().assert_valid_with_walk(
        k,
        r.list.as_deref_mut(),
        r.level,
        basis_key,
        walk,
        None,
    );
    walk.depth = depth;
    let basis_ok = basis_result?;
    rtn &= curve_bounded_report(r, 0, basis_ok)?;
    // Every owned value is evaluated through the same kernel context.
    rtn &= curve_bounded_report(r, 3, true)?;

    for (curves, test, context_test) in [
        (bounded.boundaries_3d(), 1, 4),
        (bounded.boundaries_uv(), 2, 5),
    ] {
        for curve in curves {
            let key = walk.key()?;
            let polar_key = walk.key()?;
            let mut curve = curve.clone_for_evaluation()?;
            let ok = crate::topology::brep::validation::standalone_curve_assert_valid(
                k,
                &mut curve,
                r.list.as_deref_mut(),
                r.level,
                key,
                polar_key,
            )?;
            rtn &= curve_bounded_report(r, test, ok)?;
            rtn &= curve_bounded_report(r, context_test, true)?;
        }
    }
    Ok(rtn)
}
