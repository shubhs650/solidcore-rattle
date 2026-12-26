// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::plane::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::plane::p1::*;
pub(crate) use ::solidcore_geometry5::surface::plane::p1::*;
pub(crate) use ::solidcore_geometry6::surface::plane::p1::*;
pub(crate) use ::solidcore_geometry8::surface::plane::p1::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::blend::fillet_section::interval::Ivl;
use crate::curve::contact::NativeSupport;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::iso_curve::IsoCurve;
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_point_distance, plane_point_distance,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_same, scaled_zero, tol3d};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::kernel::Kernel;
use crate::math::{
    max2, min2, rad_to_deg, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQ, EFF_ZERO_SQRT,
    INFINITE_PARAMETER,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType,
};
use crate::nurbs::knots::Side;
use crate::nurbs::math::MAX_DERIVATIVE;
use crate::surface::surface::p1::{self as surface_p1, SecondDerivatives};
use crate::surface::surface::p2::{Surface, SurfaceKind, PLANE_TYPE};
use crate::surface::surface::p4::FaceTest;
use crate::surface::surface_cache::p1::SurfaceCache;

/// Methods of [`Plane`] that need more than its own crate has.
pub trait PlaneInGeometry9: Sized {
    fn global_line_intersect<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: O,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
    fn global_line_intersect_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: Option<O>,
        cache: Option<&mut SurfaceCache<O>>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
    fn drop_curve(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol: f64,
        keep_all: bool,
        creating_uv_trim_curve: bool,
        owner: Option<ObjectRef>,
    ) -> Result<PlaneDropCurve>;
    fn coincidence_check(
        &self,
        k: &Kernel,
        other: &Surface,
        tol_3d: f64,
        whole_surface: bool,
    ) -> Result<Coincidence>;
    fn surface_overlap(
        &self,
        k: &Kernel,
        other: &Surface,
        domain0: &Extent2d,
        domain1: &Extent2d,
        tol_3d: f64,
        ang_tol_deg: f64,
        res: Coincidence,
    ) -> Result<Coincidence>;
}

impl PlaneInGeometry9 for Plane {
    /// Intersections of the line `line_point + t * line_vector` with the plane over
    /// `uv_domain` (`GlobalLineIntersect`): the line is infinite, a segment over
    /// `line_interval`, or a ray from `t = 0` (`fire_ray`). A line not parallel to
    /// the plane gives at most one single-value solution `(t, u, v)` (Cramer's rule,
    /// `uv` clamped to the domain, within `distance_tolerance`); a line in the plane
    /// gives the range of its part over the domain. Solutions name no objects, except
    /// those of the general intersector (a line in the plane meeting the domain in
    /// a single line parameter), which name `surface`, this plane's handle.
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` for a zero line vector; `SM_ERR` for a vanishing determinant;
    /// [`SolidError::Unported`] from the unported callees of the general
    /// `SmSurface::GlobalLineIntersect` (a line in the plane meeting the domain in a
    /// single line parameter).
    fn global_line_intersect<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: O,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        self.global_line_intersect_in(
            k,
            Some(surface),
            None,
            uv_domain,
            line_point,
            line_vector,
            line_interval,
            fire_ray,
            distance_tolerance,
        )
    }

    /// [`Plane::global_line_intersect`] whose general intersector runs over `cache`,
    /// this plane's surface cache when the caller holds it (see
    /// [`Surface::global_line_intersect_in`]); `surface` (optional) is the plane's
    /// handle.
    ///
    /// # Errors
    ///
    /// Those of [`Plane::global_line_intersect`].
    fn global_line_intersect_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: Option<O>,
        cache: Option<&mut SurfaceCache<O>>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        self.global_line_intersect_with_base(
            uv_domain,
            line_point,
            line_vector,
            line_interval,
            fire_ray,
            distance_tolerance,
            |sub_interval| {
                Surface::from(self.clone()).base_global_line_intersect_in(
                    k,
                    surface,
                    cache,
                    uv_domain,
                    line_point,
                    line_vector,
                    Some(sub_interval),
                    fire_ray,
                    distance_tolerance,
                )
            },
        )
    }

    /// Drops `curve` over `interval` onto the plane over `uv_domain` (`DropCurve`).
    ///
    /// A line (an `SmLine`, or a curve `IsLine` finds straight) gives the UV line of
    /// its projection trimmed to the domain (none when it misses the domain or is
    /// degenerate), kept when `keep_all` or its end points drop within
    /// `approx_tol`; unless `creating_uv_trim_curve`, a trimmed line also trims the
    /// curve interval. Otherwise a B-spline kind is trimmed to `interval` and its
    /// control points are projected and clamped to the domain: the UV B-spline of
    /// those points is exact when no clamp moves a point off its normal line by more
    /// than `approx_tol`, and is kept when `keep_all` or every control point drops
    /// within `approx_tol`. An analytic ellipse proved strictly inside the UV rectangle
    /// keeps its unclamped affine projection even when its control hull extends outside.
    /// Everything else is the general `SmSurface::DropCurve`, run
    /// on the plane with its `owner` (the plane's `m_pOwner`, which a bare [`Plane`]
    /// does not carry: pass the owning [`Surface`]'s [`Surface::owner`]; without the
    /// face tolerance its B-rep records on that surface, which the crate's
    /// `drop_curve_owned_by` also passes, a face owner makes the general drop return
    /// `Unported`).
    ///
    /// # Errors
    ///
    /// Those of the curve evaluations and constructions and of the general
    /// `SmSurface::DropCurve` ([`Surface::drop_curve_base`]).
    fn drop_curve(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol: f64,
        keep_all: bool,
        creating_uv_trim_curve: bool,
        owner: Option<ObjectRef>,
    ) -> Result<PlaneDropCurve> {
        self.drop_curve_in(
            k,
            uv_domain,
            curve,
            interval,
            approx_tol,
            keep_all,
            creating_uv_trim_curve,
            owner,
            None,
            None::<DropSolveContext<'_, crate::surface::surface::p4::NoObject>>,
            None,
        )
    }

    /// Whether `other` coincides with the plane within `tol_3d` (`CoincidenceCheck`):
    /// over both whole domains (`whole_surface`) or over any overlap.
    ///
    /// `other` must be planar; another plane must be parallel (within the angle that
    /// moves this plane's far end by `tol_3d`) and through this plane's origin. For
    /// whole surfaces the four corners must match and either `other` is bilinear or
    /// five interior samples lie on the plane with parallel normals. For an overlap
    /// of two planes, a corner of `other` must project inside this domain, an edge of
    /// `other` must cross it over at least `tol_3d`, or this plane's middle must
    /// project inside `other`'s domain. For an overlap with another surface, a
    /// boundary curve of one must meet one of the other with matching normals and
    /// in-plane second derivatives, or the middle of one must drop onto the other.
    ///
    /// # Errors
    ///
    /// Those of the evaluations of `other`; [`SolidError::Unported`] from `IsPlanar` of
    /// `other` (see [`Surface::is_planar`]) and the unported callees of the overlap
    /// test.
    fn coincidence_check(
        &self,
        k: &Kernel,
        other: &Surface,
        tol_3d: f64,
        whole_surface: bool,
    ) -> Result<Coincidence> {
        // init output
        let mut res = Coincidence {
            are_coincident: false,
            max_distance: -1.0,
        };

        // low work - surfaces are the same
        if let SurfaceKind::Plane(p) = other.kind() {
            if core::ptr::eq(core::ptr::from_ref(p), core::ptr::from_ref(self)) {
                res.are_coincident = true;
                res.max_distance = 0.0;
                return Ok(res);
            }
        }

        // Quick check: other surface would have to be planar.
        if !surface_is_planar(k, other, tol_3d)? {
            return Ok(res);
        }

        // locals
        let mut dist_sq = 0.0;
        let mut max_dist = -1.0;

        let domain0 = self.natural_uv_domain();
        let domain1 = other.natural_uv_domain_with_nurb(k)?;

        let plane_pnt0 = self.position.origin();
        let plane_norm0 = self.position.z_axis();

        // find an angle tolerance that makes a plane this size deviate by the given tol.
        let size = Vec2::new(
            self.anal_uv_domain.u_interval().length() * self.uv_scale.x,
            self.anal_uv_domain.v_interval().length() * self.uv_scale.y,
        );
        let ang_tol_deg = rad_to_deg(tol_3d / size.length());

        // Special for planes: rule out cases where infinite planes don't coincide.
        let other_plane = match other.kind() {
            SurfaceKind::Plane(p) => Some(p),
            _ => None,
        };

        if let Some(op) = other_plane {
            let other_pos = op.position();

            // Check normals.
            let other_norm = other_pos.z_axis();
            if !other_norm.is_parallel_to(plane_norm0, ang_tol_deg) {
                return Ok(res);
            }

            // Check positions.
            let dist = plane_point_distance(plane_pnt0, plane_norm0, other_pos.origin())?;
            if dist > tol_3d {
                return Ok(res);
            }
        }

        if whole_surface {
            res.are_coincident = false;

            // First, all four corner points must match.
            let mut corners0 = Vec::with_capacity(4);
            let mut corners1 = Vec::with_capacity(4);
            for ii in 0..2 {
                for jj in 0..2 {
                    let (fi, fj) = (f64::from(ii), f64::from(jj));
                    corners0.push(self.evaluate_point(domain0.evaluate(fi, fj)));
                    corners1.push(other.evaluate_point(k, domain1.evaluate(fi, fj))?);
                }
            }

            // All four points of other must match one of ours.
            let tol_sq = tol_3d * tol_3d;
            for c0 in &corners0 {
                for c1 in &corners1 {
                    dist_sq = c0.distance_squared(*c1);
                    if dist_sq <= tol_sq {
                        break; // Found a match.
                    }
                }
                if dist_sq > tol_sq {
                    break; // this-plane point did not find a match.
                }
            }

            if dist_sq > tol_sq {
                return Ok(res); // Some corner did not match.
            }

            // If the other surface is a plane as well, we're done (bilinear suffices).
            if other.is_bilinear(k) {
                res.max_distance = sqrt(dist_sq);
                res.are_coincident = true;
                return Ok(res);
            }

            // Match some points.  Midpoint and four around, not exact.
            let uvs = [
                Point2::new(0.51, 0.48),
                Point2::new(0.27, 0.23),
                Point2::new(0.27, 0.77),
                Point2::new(0.72, 0.77),
                Point2::new(0.72, 0.23),
            ];
            for uv1 in uvs {
                let pt1 = other.evaluate_point(k, uv1)?;
                let dist = plane_point_distance(plane_pnt0, plane_norm0, pt1)?;

                if dist > max_dist {
                    max_dist = dist;
                    res.max_distance = dist;
                }

                if dist > tol_3d {
                    return Ok(res);
                }

                // Also check normals.
                let norm1 = surface_evaluate_normal(k, other, uv1)?;
                if !norm1.is_parallel_to(plane_norm0, ang_tol_deg) {
                    return Ok(res);
                }
            }

            // Still here -- must be coincident.
            res.are_coincident = true;
            return Ok(res);
        }

        // Now, check for any coincident overlap.
        if let Some(op) = other_plane {
            return Ok(self.plane_overlap(op, &domain0, &domain1, tol_3d, res));
        }

        // Checking partial overlap, and the other surface is not an SmPlane.
        self.surface_overlap(k, other, &domain0, &domain1, tol_3d, ang_tol_deg, res)
    }

    /// The overlap test of [`Plane::coincidence_check`] with a planar surface that is
    /// not an `SmPlane`: boundary curve intersections, then mutual middle drops.
    fn surface_overlap(
        &self,
        k: &Kernel,
        other: &Surface,
        domain0: &Extent2d,
        domain1: &Extent2d,
        tol_3d: f64,
        ang_tol_deg: f64,
        mut res: Coincidence,
    ) -> Result<Coincidence> {
        // Create two sets of boundary curves.
        let bdrys_3d0 = create_natural_uv_trim_curves(k, &Surface::from(self.clone()), domain0)?;
        let bdrys_3d1 = create_natural_uv_trim_curves(k, other, domain1)?;

        // We'll be checking normals, and this plane's normal never changes.
        let norm0 = self.position.z_axis();

        // Also, our first derivatives never change.
        let su0 = self.position.x_axis() * self.uv_scale.x;
        let sv0 = self.position.y_axis() * self.uv_scale.y;

        // degenerate inner curves, computed once
        let mut crv1_degen = Vec::with_capacity(bdrys_3d1.len());
        for c in &bdrys_3d1 {
            crv1_degen.push(match c {
                Some(c) => c.is_degenerate(k, EFF_ZERO, None)?,
                None => false,
            });
        }

        // out-of-plane test of the other surface's derivatives
        let out_of_plane = |v: Vec3| norm0.dot(v).abs() > ang_tol_deg;

        // Set this True as default, so that we can just return if found.
        res.are_coincident = true;

        for (ii, crv0) in bdrys_3d0.iter().enumerate() {
            let Some(crv0) = crv0 else { continue };
            if crv0.is_degenerate(k, EFF_ZERO, None)? {
                continue;
            }

            let crv_dom0 = if ii == 0 || ii == 2 {
                domain0.u_interval()
            } else {
                domain0.v_interval()
            };

            for (jj, crv1) in bdrys_3d1.iter().enumerate() {
                let Some(crv1) = crv1 else { continue };
                if crv1_degen.get(jj).copied().unwrap_or(false) {
                    continue;
                }

                let crv_dom1 = if jj == 0 || jj == 2 {
                    domain1.u_interval()
                } else {
                    domain1.v_interval()
                };

                // Check for an intersection.
                let sols = match crv0.global_curve_intersect(
                    k,
                    &crv_dom0,
                    crv1,
                    &crv_dom1,
                    tol_3d,
                    &CurveIntersectOptions::<NoObject>::default(),
                ) {
                    Ok(s) => s,
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    Err(_) => continue,
                };
                if sols.is_empty() {
                    continue;
                }

                for sol in sols.as_slice() {
                    // use an end point of the solution
                    let t0 = sol.start.parameters[0];
                    let t1 = sol.start.parameters[1];

                    // Get the surface uv's from the edge curve params.
                    let (_uv0, uv_binorm0) = boundary_uv(domain0, ii, t0);
                    let (uv1, uv_binorm1) = boundary_uv(domain1, jj, t1);
                    let norm1 = surface_evaluate_normal(k, other, uv1)?;

                    if !norm1.is_parallel_to(norm0, ang_tol_deg) {
                        continue;
                    }

                    // Have to check 2nd order terms: cyl with seam in plane.
                    let d2 = evaluate_2nd_derivatives(k, other, uv1)?;
                    if out_of_plane(d2.du)
                        || out_of_plane(d2.dv)
                        || out_of_plane(d2.duu)
                        || out_of_plane(d2.duv)
                        || out_of_plane(d2.dvv)
                    {
                        continue;
                    }

                    if sol.solution_type == SolutionType::SingleValue {
                        // If this hits the interior of both boundaries
                        if !crv_dom0.is_value_on_boundary(t0, EFF_ZERO).0
                            && !crv_dom1.is_value_on_boundary(t1, EFF_ZERO).0
                        {
                            return Ok(res);
                        }
                    } else {
                        // Range solution: edge-to-edge. Need to check binormals.
                        let binorm_3d0 = uv_binorm0.x * su0 + uv_binorm0.y * sv0;
                        let (_, su1, sv1) = evaluate_1st_derivatives(k, other, uv1)?;
                        let binorm_3d1 = uv_binorm1.x * su1 + uv_binorm1.y * sv1;
                        if binorm_3d0.dot(binorm_3d1) > 0.0 {
                            return Ok(res);
                        }
                    }
                }
            }
        }

        // If there is coincidence, then one surface completely contains the other.
        // Drop to this first because planes are easy.
        let uv1 = domain1.mid();
        let pt1 = other.evaluate_point(k, uv1)?;
        let (success, _uv0, dist) =
            surface_drop_point(k, &Surface::from(self.clone()), pt1, domain0)?;

        // Also set output argument:
        if dist > res.max_distance {
            res.max_distance = dist;
        }

        if success && dist <= tol_3d {
            // Point coincidence, check 2nd order terms, not just normals.
            let d2 = evaluate_2nd_derivatives(k, other, uv1)?;
            if in_plane(norm0, &d2, ang_tol_deg) {
                return Ok(res);
            }
        }

        // Repeat the other way around.
        let uv0 = domain0.mid();
        let pt0 = self.evaluate_point(uv0);
        let (success, uv1, dist) = surface_drop_point(k, other, pt0, domain1)?;

        // Also set output argument:
        if dist > res.max_distance {
            res.max_distance = dist;
        }

        if success && dist <= tol_3d {
            let d2 = evaluate_2nd_derivatives(k, other, uv1)?;
            if in_plane(norm0, &d2, ang_tol_deg) {
                return Ok(res);
            }
        }

        // If we arrive here, we haven't found coincidence.
        res.are_coincident = false;
        Ok(res)
    }
}

/// `sm_IsGrazingIntersection`: whether the curve/line intersection at `curve_param`
/// / `line_param` is a graze, i.e. the tangents are parallel and the curve has
/// curvature there.
///
/// # Errors
///
/// Those of the curve evaluation (upstream ignores its status).
pub fn is_grazing_intersection(
    k: &Kernel,
    curve: &Curve,
    curve_param: f64,
    line: &Line,
    line_param: f64,
) -> Result<bool> {
    // Method: check tangents.  If parallel, then as long as the curve
    // has any curvature, it's a graze.
    let curve_eval = curve.evaluate(k, curve_param, 2, false, true)?;
    let line_eval = line.evaluate(line_param, 1);
    let c1 = curve_eval.get(1).copied().unwrap_or(Vec3::ZERO);
    let c2 = curve_eval.get(2).copied().unwrap_or(Vec3::ZERO);
    let l1 = line_eval.get(1).copied().unwrap_or(Vec3::ZERO);
    if !c1.is_parallel_to(l1, EFF_ZERO_DEG) {
        return Ok(false);
    }

    // Check curvature.  If the 2nd deriv has a component that's not parallel
    // to the 1st deriv, there is curvature.
    let cross = c1.cross(c2);
    Ok(cross.length_squared() > EFF_ZERO_SQ)
}

/// `SmSurface::Evaluate1stDerivatives(uv, TRUE, TRUE, ..)`.
fn evaluate_1st_derivatives(k: &Kernel, s: &Surface, uv: Point2) -> Result<(Point3, Vec3, Vec3)> {
    surface_p1::evaluate_1st_derivatives(k, s, uv, Side::Left, Side::Left)
}

/// `SmSurface::Evaluate2ndDerivatives(uv, TRUE, TRUE, ..)`.
fn evaluate_2nd_derivatives(k: &Kernel, s: &Surface, uv: Point2) -> Result<SecondDerivatives> {
    surface_p1::evaluate_2nd_derivatives(k, s, uv, Side::Left, Side::Left)
}

// ---- unported callees ---------------------------------------------------------------------

/// `crOther.IsPlanar(tol)`: a plane is planar; other kinds run `SmSurface::IsPlanar`.
fn surface_is_planar(k: &Kernel, s: &Surface, tol: f64) -> Result<bool> {
    Ok(s.is_planar(k, tol)?.is_planar)
}

/// `crOther.EvaluateNormal(uv, TRUE, TRUE, ..)`: the plane override; other kinds run
/// `SmSurface::EvaluateNormal`.
fn surface_evaluate_normal(k: &Kernel, s: &Surface, uv: Point2) -> Result<Vec3> {
    s.evaluate_normal(k, uv, Side::Left, Side::Left)
}

/// `SmSurface::CreateNaturalUVTrimCurves(ctx, domain, SM_SP_V, FALSE, ..)`: the 3D
/// boundary curves.
fn create_natural_uv_trim_curves(
    k: &Kernel,
    s: &Surface,
    domain: &Extent2d,
) -> Result<Vec<Option<Curve>>> {
    let t = s.create_natural_uv_trim_curves(k, domain, SurfParamType::V, false)?;
    Ok(t.curves_3d.into_iter().map(Some).collect())
}

/// `SmSurface::DropPoint(pt, domain, NULL, bSuccess, uv, dist, bIsMulti,
/// SM_SO_NORMALIZE)`: success, uv and distance.
fn surface_drop_point(
    k: &Kernel,
    s: &Surface,
    pt: Point3,
    domain: &Extent2d,
) -> Result<(bool, Point2, f64)> {
    let opts = crate::surface::surface::p5::DropPointOptions {
        operation: SolverOperation::Normalize,
        ..Default::default()
    };
    let r = s.drop_point::<crate::surface::surface::p4::NoObject>(k, pt, domain, &opts)?;
    Ok((r.success, r.result_uv, r.gap))
}
