// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::plane::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::plane::p2::*;
pub(crate) use ::solidcore_geometry5::surface::plane::p2::*;
pub(crate) use ::solidcore_geometry6::surface::plane::p2::*;
use crate::methods::*;

use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::p2::foot_angle;
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{self, next_up};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::{line_coplanar_ellipse_intersect, CoplanarEllipse};
use crate::geom::global_solver::{GlobalSolve, GlobalSolver, SolverOperation};
use crate::geom::matrix::Matrix;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{
    ObjectKind, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::{are_same, is_zero, is_zero_to_tol, within_contact_tol, ZONE_TOL_3D};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{BSplineSurface, BoundingBoxRequest};
use crate::nurbs::knots::Side;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p1::{evaluate_1st_derivatives, SurfaceIntersectContext};
use crate::surface::surface::p2::SurfaceIntersection;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p7::base_evaluate_normal;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

use super::p1::Plane;

/// Methods of [`Plane`] that need more than its own crate has.
pub trait PlaneInGeometry8Part2: Sized {
    fn transform_notifying(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        notify: &mut EditNotify<'_>,
    ) -> Result<()>;
    fn is_nurb_surface_plane(
        k: &Kernel,
        test: &BSplineSurface,
        tolerance_scale: f64,
    ) -> Result<Option<Self>>;
}

impl PlaneInGeometry8Part2 for Plane {
    /// [`Plane::transform`] with the edit notifications of its NURB transform
    /// ([`BSplineSurface::transform_notifying`]) sent through `notify`.
    ///
    /// # Errors
    ///
    /// Those of [`Plane::transform`] and of `notify`.
    fn transform_notifying(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        notify: &mut EditNotify<'_>,
    ) -> Result<()> {
        let identity_scale = Vec3::new(1.0, 1.0, 1.0);

        // no work - identity transform
        if rotate_n_move.is_identity(EFF_ZERO) && scale.is_none_or(|s| s.approx_eq(identity_scale))
        {
            return Ok(());
        }

        // apply m_pNurb (SmBSplineSurface::Transform makes a missing NURB)
        self.ensure_nurb();
        self.base
            .transform_notifying(rotate_n_move, scale, notify)?;

        // when scaling
        if let Some(s) = scale {
            if !(s.x == 1.0 && s.y == 1.0 && s.z == 1.0) {
                // scaling must be isotropic
                if !are_same(s.x, s.y) || !are_same(s.x, s.z) {
                    return Err(SolidError::surface(
                        OP_XFORM,
                        SurfaceFailure::ScaleNotUniform,
                    ));
                }
                // a zero scale collapses the plane to a point, a non-finite one leaves no
                // net: the caller's scale, not a plane the transform lost
                if s.x == 0.0 || !s.x.is_finite() {
                    return Err(SolidError::surface(
                        OP_XFORM,
                        SurfaceFailure::ScaleNotUniform,
                    ));
                }
            }
        }

        // check transformed m_pNurb for planarity and gen transformed Plane parameters
        let Some(nurb) = self.base.gw_nurb() else {
            return Err(Failure::new(
                OP_XFORM,
                SurfaceFailure::Defect {
                    why: "the plane's NURB is missing after the B-spline transform above \
                          succeeded, which fails without a NURB",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error());
        };
        let bss = BSplineSurface::from_nurb(nurb.clone(), true);
        let mut plane = None;
        for tol_scale in [1.0, 10.0, 100.0, 1000.0] {
            plane = Self::is_nurb_surface_plane(k, &bss, tol_scale)?;
            if plane.is_some() {
                break;
            }
        }
        // The test evaluates the tangents (the evaluation refuses them below the surface's
        // derivative limit), measures them and their cross product (the normal) only above
        // the kernel's zero squared, and a square that overflows has no angle: a scale that
        // takes them there leaves a plane the test cannot see, which is the scale's, not the
        // kernel's.
        if plane.is_none() {
            let at = bss.natural_uv_domain().evaluate(0.0, 0.0);
            let unmeasurable = Failure::new(OP_XFORM, SurfaceFailure::PlaneTangentUnmeasurable);
            match evaluate_1st_derivatives(k, &bss, at, Side::Left, Side::Left) {
                Ok((_, du, dv)) => {
                    if [du, dv, du.cross(dv)].iter().any(|d| {
                        let length_squared = d.length_squared();
                        !(length_squared > EFF_ZERO_SQ && length_squared.is_finite())
                    }) {
                        return Err(unmeasurable.into_error());
                    }
                }
                // main swallowed the evaluation's error and failed with `SM_ERR`: only an
                // unported call, a cancellation or a missing preparation goes out as itself
                Err(
                    e @ (SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }
                    | SolidError::PreparationRequired { .. }),
                ) => return Err(e),
                Err(e) => return Err(unmeasurable.caused_by(e).into_error()),
            }
        }
        // Something wrong here if scaling a plane does not produce a plane.
        let plane = plane.ok_or_else(|| {
            SolidError::surface(
                OP_XFORM,
                SurfaceFailure::Defect {
                    why: "the plane's bilinear NURB, moved rigidly and scaled uniformly by a \
                          finite, non-zero factor, with tangents the test measures (all \
                          checked above), no longer tests as a plane at 1000 times the \
                          tolerance, though such a transform keeps every net planar",
                },
            )
        })?;

        // save the transformed plane parameters
        self.position = plane.position;
        self.anal_uv_domain = plane.anal_uv_domain;
        self.uv_scale = plane.uv_scale;
        Ok(())
    }

    /// The plane with the parameterisation of `test` when `test` is one
    /// (`IsNurbSurfacePlane`): the first derivatives at the natural domain corners
    /// `(1, 1)` and `(0, 0)` are perpendicular and their normals parallel to the normal
    /// near the centre (angle tolerance `tolerance_scale * 1e-4` degrees), and ten test
    /// points lie within `SM_EFF_ZERO_SQRT * (1 + |origin|)` of the plane built from
    /// the `(0, 0)` derivatives. The plane is re-parameterised to the natural domain
    /// of `test` (which makes its NURB). `None` when `test` is not a plane. The origin
    /// is placed along the final, perpendicular axes (WR-652), so a small adjustment of
    /// the Y axis is not magnified across a distant UV minimum.
    ///
    /// # Errors
    ///
    /// Upstream's `SER` statuses (returned as a `TRUE` result without plane): a
    /// failing test-point evaluation, a degenerate Y axis; [`SolidError::Unported`]
    /// from the evaluations.
    fn is_nurb_surface_plane(
        k: &Kernel,
        test: &BSplineSurface,
        tolerance_scale: f64,
    ) -> Result<Option<Self>> {
        // (HIGHER_ORDER_USE_ANALYTICS: no degree or control point limit)

        // surface locals
        let uv_domain = test.natural_uv_domain();
        let mut origin = Vec3::UNDEF;
        let mut x_axis = Vec3::UNDEF;
        let mut y_axis = Vec3::UNDEF;

        // get surface throughPoint, tangents, and normal at natural domain upper corner
        // (SE: a failed evaluation keeps the previous values)
        if let Some((p, du, dv)) = ignored(evaluate_1st_derivatives(
            k,
            test,
            uv_domain.evaluate(1.0, 1.0),
            Side::Left,
            Side::Left,
        ))? {
            (origin, x_axis, y_axis) = (p, du, dv);
        }
        let mut normal_at_max = x_axis.cross(y_axis);

        // pick angle tolerance
        let angle_tol = tolerance_scale * 0.0001; // 1/10000 of a degree

        // not a plane - UTangent not perpendicular to VTangent
        if !x_axis.is_perpendicular_to(y_axis, angle_tol) {
            return Ok(None);
        }

        // pick spatial tolerances
        let tol = EFF_ZERO_SQRT * (1.0 + origin.max_dimension());
        let tol_sq = tol * tol;

        // get surface throughPoint, tangents, and normal at natural domain lower corner
        if let Some((p, du, dv)) = ignored(evaluate_1st_derivatives(
            k,
            test,
            uv_domain.evaluate(0.0, 0.0),
            Side::Left,
            Side::Left,
        ))? {
            (origin, x_axis, y_axis) = (p, du, dv);
        }
        let normal_at_origin = x_axis.cross(y_axis);

        // not a plane - UTangent not perpendicular to VTangent
        if !x_axis.is_perpendicular_to(y_axis, angle_tol) {
            return Ok(None);
        }

        // not a plane - origin and max normal vectors not parallel
        if !normal_at_origin.is_parallel_to(normal_at_max, angle_tol) {
            return Ok(None);
        }

        // get normal near domain center (SE)
        if let Some(n) = ignored(base_evaluate_normal(
            k,
            test,
            uv_domain.evaluate(0.45, 0.56),
            Side::Left,
            Side::Left,
        ))? {
            normal_at_max = n;
        }

        // not a plane - center and origin normal vectors not parallel
        if !normal_at_origin.is_parallel_to(normal_at_max, angle_tol) {
            return Ok(None);
        }

        // set up plane origin and X/Y axis (Unitize statuses ignored)
        let uv_scale = Vec2::new(x_axis.length(), y_axis.length());
        let x_axis = x_axis.unitize_or_z();
        let mut y_axis = y_axis.unitize_or_z();

        // Force XAxis and YAxis to be nicely perpendicular
        if x_axis.dot(y_axis).abs() > EFF_ZERO {
            y_axis = x_axis.cross(y_axis).cross(x_axis);
            y_axis = y_axis.unitize().map_err(|e| {
                Failure::new(OP_NURB, SurfaceFailure::NurbAxesParallel)
                    .caused_by(e)
                    .into_error()
            })?;
        }

        // Move the origin to correspond to the zero [u=0, v=0] parameter, along the
        // final axes (WR-652: upstream used the Y axis before it was made perpendicular,
        // so a domain far from v = 0 magnified the turn).
        let new_origin = origin
            - uv_domain.min().x * x_axis * uv_scale.x
            - uv_domain.min().y * y_axis * uv_scale.y;

        // construct temporary new plane (m_pNurb == NULL)
        let mut plane = Self::new(new_origin, x_axis, y_axis, uv_scale, &uv_domain);

        // Now test about 10 points along surface just to make sure.
        let uvs = [
            uv_domain.evaluate(0.3, 0.4),
            uv_domain.evaluate(0.2, 0.1),
            uv_domain.evaluate(0.6, 0.4),
            uv_domain.evaluate(0.7, 0.7),
            uv_domain.evaluate(0.8, 0.9),
            uv_domain.evaluate(0.4, 0.6),
            uv_domain.evaluate(0.9, 0.2),
            uv_domain.evaluate(0.6, 0.1),
            uv_domain.evaluate(0.1, 0.8),
            uv_domain.evaluate(1.0, 0.0),
        ];
        for uv in uvs {
            // when any point is not a plane - return not a plane
            let orig_pnt = test.evaluate_point(uv)?;
            let plane_pnt = plane.evaluate_point(uv);
            if orig_pnt.distance_squared(plane_pnt) > tol_sq {
                return Ok(None);
            }
        }

        // reparameterize the NURB so that AnalyticSurface->NurbDomain ==
        // InputSurface->NurbDomain (status ignored)
        ignore_status(plane.reparameterize(&test.natural_uv_domain()))?;

        // (Notify(SM_NO_COPY) copies the test surface's attributes: not modelled)
        Ok(Some(plane))
    }
}
