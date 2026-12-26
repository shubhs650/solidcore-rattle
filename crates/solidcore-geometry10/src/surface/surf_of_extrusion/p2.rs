// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmSurfOfExtrusion`, part 2: the special-case surface/surface intersections of a
//! surface of extrusion (with a plane, a cylinder and another surface of extrusion,
//! and their dispatcher `GlobalSurfaceIntersect`), the recognition of a B-spline
//! surface as an extrusion (`IsNurbSurfaceSurfOfExtrusion`), trimming to a NURB
//! domain and database input.
//!
//! Upstream: `source/SMLib/src/SmSurfOfExtrusion.cpp`,
//! `source/SMLib/inc/SmSurfOfExtrusion.h`.
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`SurfOfExtrusion::global_surface_intersect`], [`IntersectTarget`] | `GlobalSurfaceIntersect`        |
//! | [`SurfOfExtrusion::intersect_with_plane`], [`ExtrusionIntersection`] | `IntersectWithPlane`          |
//! | [`SurfOfExtrusion::intersect_with_cylinder`]      | `IntersectWithCylinder`                          |
//! | [`SurfOfExtrusion::intersect_with_surf_of_extrusion`] | `IntersectWithSurfOfExtrusion`               |
//! | [`SurfOfExtrusion::is_nurb_surface_surf_of_extrusion`] | `IsNurbSurfaceSurfOfExtrusion` (static)     |
//! | [`SurfOfExtrusion::trim_with_domain`]             | `TrimWithDomain`                                 |
//! | [`SurfOfExtrusion::read_from_db`]                 | `ReadFromDB` (static)                            |
//!
//! Deviations:
//! - **Free surfaces.** `GlobalSurfaceIntersect` takes its other surface as an
//!   [`IntersectTarget`] (a plane, a cone, a surface of extrusion, or a [`Surface`] of
//!   any kind); `IntersectWithPlane`'s classification and the general intersection
//!   run on ownerless [`Surface`] stand-ins of the surfaces (no face reaches them).
//!   Through
//!   [`crate::surface::surface::SurfaceKind::SurfOfExtrusion`] the `SmSurface` dispatch
//!   passes the real surfaces instead (`global_surface_intersect_on`,
//!   `intersect_with_plane_on`, with the plane's face tolerance for its boxes and the
//!   plane/plane intersection).
//! - **Outputs.** Out-params become return values ([`ExtrusionIntersection`]). Upstream
//!   lets the caller pass `NULL` for each output array, but `IntersectWithPlane`,
//!   `IntersectWithCylinder` and `IntersectWithSurfOfExtrusion` dereference the 3D
//!   curve array unconditionally; here every output is always produced (with
//!   `pOpt3DCurves` and `pOptCurveTypes` present upstream's choices do not depend on
//!   the others). The UV curves upstream adds are `NULL` (`None`). `SmContext`
//!   arguments and the arguments upstream marks `NotUsed` are dropped; the
//!   approximation tolerance is the caller's `double`, converted as upstream's
//!   `SmApproxTol3d` parameter (its magnitude; `SM_USE_DEFAULT` is half the zone
//!   tolerance) by each special case and before the general intersection.
//! - **Statuses.** Calls whose status upstream ignores keep upstream's values, except
//!   that [`SolidError::Unported`] always propagates and a failure whose output
//!   upstream would read uninitialised (the generator's evaluation at a plane
//!   intersection, the projection of the generator, the surface evaluations of
//!   `IsNurbSurfaceSurfOfExtrusion`) is returned. A failed `CreateDirectrixFromPoint`
//!   (`pCrv` stays `NULL`) or `CreateIsoCircleFromPoint` (the circle stays `NULL`)
//!   is skipped as upstream; the null circle is then an `SM_ERR_NULL_POINTER` where
//!   upstream would dereference it (parallel extrusion and cylinder axes).
//!   `IsNurbSurfaceSurfOfExtrusion` returns `SmBoolean`; its `SER`s return the
//!   failing status as the boolean: here they are errors.
//! - **`IntersectWithPlane` tangent heuristic.** The first plane intersection point
//!   is only recorded when the first solution makes a curve (upstream then compares
//!   later points with an uninitialised point): here such a comparison is false.
//! - **Out-of-bounds evaluation.** As in part 1, `SmTemporaryChangeValue` gives the
//!   generator the surface's out-of-bounds flag (only a B-spline generator reads it,
//!   and the surface's setter already keeps both equal).
//! - **`ReadFromDB`.** The generator's owner is not set (as part 1). An orientation
//!   code outside `SmCurveOrientType` is `InvalidInput` (upstream stores it). A
//!   generator not derived from `SmBSplineCurve` is `InvalidInput` (upstream only
//!   asserts, then casts). An ASCII stream whose curve type cannot be read is
//!   `InvalidInput` (upstream reads its uninitialised type variable).
//! - **`IsNurbSurfaceSurfOfExtrusion`** does not copy the attributes of the test
//!   surface (`Notify(SM_NO_COPY, ..)`): a free [`BSplineSurface`] has none here.
//!   `TrimWithDomain`'s edit notifications are not modelled either.
//! - **General intersection.** When a special case needs more, the general
//!   intersection replaces its curves (`SmSurfaceIntersector::DoIntersection` resets
//!   the output arrays upstream).
//! - **`sm_IntersectGenerators` status.** `IntersectWithCylinder` and
//!   `IntersectWithSurfOfExtrusion` ignore it as upstream: a failure keeps the curves
//!   and types already added, with no more intersections needed (upstream clears the
//!   flag before its first failure). [`SolidError::Unported`] and
//!   [`SolidError::InvalidInput`] (an input upstream would not survive) propagate.
//! - **Coincident patch (not upstream).** `IntersectWithPlane` hands a generator lying
//!   in the plane over a range to the general intersection, whose answer then depends
//!   on its tolerance. Here the patch's boundary is the answer (typed
//!   `RegionBoundary`, cut to the plane domain; `plane_patch`), when a control-net
//!   certificate shows the patch in the plane; else the general intersection as
//!   upstream.
//! - **Plane-parallel sweep.** Classify against the supplied plane using the sweep
//!   displacement over the full sweep interval and the generator's control-net
//!   certificate before reducing to intersecting planes.
//!   A normal inferred from a thin generator triangle can lose accuracy when its
//!   points are far from the origin. The in-plane route's deviations include this
//!   displacement plus the profile's residual, including after domain clipping.
//! - **Unresolved zero-tolerance crossing.** If sweep drift rules out the parallel
//!   construction, the general fallback must not claim empty when a positive-weight
//!   control net proves a crossing inside both requested domains. Return an explicit
//!   failure when that crossing cannot be resolved at zero tolerance.
//! - **Debug code.** The `SM_DEBUG_CODE` drawing and dumps are omitted.
pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::p2::*;
pub(crate) use ::solidcore_geometry6::surface::surf_of_extrusion::p2::*;
pub(crate) use ::solidcore_geometry9::surface::surf_of_extrusion::p2::*;
use crate::methods::*;

use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind, CurvePropertyType};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
use crate::geom::tol::{approx_tol3d, is_zero};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::curve_class::CurveClassification;
use crate::intersect::point_class::{ClassGeometry, ClassObject, ClassObjectKind, PointClassType};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BoundingBoxRequest as CurveBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest as SurfaceBoxRequest, IsoCurveOptions, SurfParamType,
};
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::surface::cone::Cone;
use crate::surface::plane::p2::PlaneOwner;
use crate::surface::plane::Plane;
use crate::surface::surface::p1::SurfaceIntersectContext;
use crate::surface::surface::p2::SurfaceIntersection;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p2::CONE_TYPE;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::volume::Volume;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

use super::p1::{
    gen_base, gen_with_out_of_bounds, intersect_generators, CurveOrientType, SurfOfExtrusion,
};
use super::plane_patch::{
    coincident_patch, curve_source_deviation, generator_crosses_plane, generator_in_plane,
    PatchInputs,
};

/// Methods of [`SurfOfExtrusion`] that need more than its own crate has.
pub trait SurfOfExtrusionInGeometry10: Sized {
    fn intersect_with_plane(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        plane: &Plane,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<ExtrusionIntersection>;
    #[allow(clippy::too_many_lines)]
    #[allow(clippy::too_many_arguments)]
    fn intersect_with_plane_on(
        &self,
        k: &Kernel,
        this: &Surface,
        uv_domain: &Extent2d,
        plane: &Plane,
        plane_owner: PlaneOwner,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<ExtrusionIntersection>;
}

impl SurfOfExtrusionInGeometry10 for SurfOfExtrusion {
    /// The special cases of the intersection with `plane` over `other_uv_domain`
    /// (`IntersectWithPlane`); `uv_domain` (this surface's NURB domain) gives the
    /// generator's interval for the closed test. The tolerance is the smaller of
    /// `approx_tol_3d` and `SM_EFF_ZERO_SQRT`.
    ///
    /// * A linear or coplanar generator whose swept plane is transverse to the
    ///   plane: the common line classified on this surface and trimmed to the
    ///   pieces inside it (crossing). A generator certified in the supplied plane
    ///   instead takes the coincident-patch construction below.
    /// * A perpendicular or independent generator whose plane is parallel to the
    ///   plane: nothing when the plane cuts the extrusion axis outside the extrusion
    ///   interval (ends snapped within the tolerance), else the generator projected
    ///   onto the plane along the extrusion, trimmed to the plane domain.
    /// * An extrusion parallel to the plane: a directrix through every generator /
    ///   plane intersection point, trimmed to the plane domain (a degenerate one when
    ///   shorter than the tolerance), touching, tangent (generator tangent within 2
    ///   degrees of the plane) or crossing; of close tangent points, and of close
    ///   points at the two ends of a closed generator, only the better solution is
    ///   kept. A range solution (generator in the plane over a range) is a coincident
    ///   patch: its boundary curves typed `RegionBoundary`, cut to the plane domain,
    ///   after the directrices of the point solutions outside the ranges (a point
    ///   solution whose directrix meets the patch declines it; one inside a range
    ///   the patch extends over is absorbed). When the patch fails a certificate, the
    ///   general intersection is needed (as upstream for every range).
    /// * Otherwise the general intersection is needed.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without generator; those of the generator's plane
    /// intersection, evaluations, closed and degenerate tests;
    /// [`SolidError::Unported`]: the first case when the planes meet in a line
    /// (`SmSurface::CurveOnClassify` up to `IntersectNaturalBounds`, unit
    /// `intersect.curve_class_p8`); the status of
    /// the plane/plane intersection is ignored as upstream (a failure gives no
    /// curves).
    fn intersect_with_plane(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        plane: &Plane,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<ExtrusionIntersection> {
        // (a free surface: this surface as an ownerless stand-in, the plane faceless)
        let this = Surface::from(self.clone_exact());
        self.intersect_with_plane_on(
            k,
            &this,
            uv_domain,
            plane,
            PlaneOwner::NoFace,
            other_uv_domain,
            approx_tol_3d,
        )
    }

    /// [`Self::intersect_with_plane`] of the surface `this` holding this extrusion (the
    /// classification's surface), with the owner of `plane` (its face's zone tolerance
    /// expands the plane's boxes, as `GetFace()->GetTolerance()` upstream).
    ///
    /// # Errors
    ///
    /// Those of [`Self::intersect_with_plane`].
    #[allow(clippy::too_many_lines)] // one upstream function
    #[allow(clippy::too_many_arguments)] // upstream's arguments and the owners
    fn intersect_with_plane_on(
        &self,
        k: &Kernel,
        this: &Surface,
        uv_domain: &Extent2d,
        plane: &Plane,
        plane_owner: PlaneOwner,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<ExtrusionIntersection> {
        // init output
        let mut out = ExtrusionIntersection::default();
        let mut deviation = 0.0_f64;
        let mut patch_output = None;

        // plane and ExtrusionSurface locals
        let plane_normal = plane.position().z_axis();
        let plane_origin = plane.position().origin();
        let ang_tol = EFF_ZERO_SQRT;
        let tol = match approx_tol_3d {
            Some(t) => approx_tol3d(k, t).min(EFF_ZERO_SQRT),
            None => EFF_ZERO_SQRT,
        };

        let gen_curve_nurb_ivl = if self.swap_uv {
            uv_domain.v_interval()
        } else {
            uv_domain.u_interval()
        };
        let swept_normal = match self.orientation {
            CurveOrientType::Linear => self.curve_vec.cross(self.extrusion_vec),
            CurveOrientType::Coplanar => self.curve_vec,
            _ => Vec3::UNDEF,
        };

        // If we are allowing out-of-bounds eval, then the gen curve needs to too.
        let gen_own = self.gen_or_null(OP_PLANE)?;
        let tmp = gen_with_out_of_bounds(gen_own, self.base.is_out_of_bounds_enabled());
        let gen = tmp.as_ref().unwrap_or(gen_own);
        let sweep_displacement = self
            .plane_sweep_displacement(k, uv_domain, plane_normal)
            .unwrap_or(f64::INFINITY);
        let sweep_parallel_to_plane = self
            .extrusion_vec
            .is_perpendicular_to(plane_normal, ang_tol)
            && sweep_displacement <= tol;
        if sweep_parallel_to_plane {
            deviation = sweep_displacement;
        }

        // When GenCurve is linear or Planar and swept in its own plane
        // and SweptPlanarSurface is not parallel to input Surface
        // Then,
        //   XSect = Line
        // A certified coincident profile uses the patch construction below. Read
        // the supplied plane directly: an inferred normal can lose accuracy on a
        // far, thin triangle. Transverse planar profiles keep classification of
        // the common line, uniting overlapping intervals from distinct roots.
        let coincident_generator =
            sweep_parallel_to_plane && generator_in_plane(gen, self.extrusion_vec, plane);
        if !coincident_generator
            && matches!(
                self.orientation,
                CurveOrientType::Linear | CurveOrientType::Coplanar
            )
            && !swept_normal.is_parallel_to(plane_normal, ang_tol)
        {
            // build a plane bigger than the Surface
            let this_plane = Plane::from_normal(self.curve_point, swept_normal);

            // get the Plane/Plane intersection line trimmed to input Plane
            //  builds an SmLine or an SmBSplineCurve made by CreateDegenerateCurve().
            //  (status ignored upstream: every failure of SmPlane::IntersectWithPlane
            //  comes before its first output, which it resets with the needs-more
            //  flag, so a failure is "no curves, no more intersections")
            // Parallel sweeps share this special case's capped distance tolerance.
            let plane_tol = if sweep_parallel_to_plane {
                Some(tol)
            } else {
                approx_tol_3d.map(|t| approx_tol3d(k, t))
            };
            let (needs_more, plane_x) = match plane.intersect_with_plane_owned(
                k,
                other_uv_domain,
                &this_plane,
                &this_plane.step_uv_domain(),
                plane_tol,
                [plane_owner, PlaneOwner::NoFace],
            ) {
                // (its warning, a status ignored upstream, comes with no curves and no
                // more intersections, as a failure does)
                Ok((needs_more, plane_x, _warning)) => (needs_more, plane_x),
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => (false, SurfaceIntersection::default()),
            };
            out.needs_more_intersections = needs_more;

            // no work - no solutions; else two planes intersect in one line
            let Some(line) = plane_x.curves_3d.into_iter().next() else {
                return Ok(out);
            };
            let line_ivl = line.natural_interval();

            // Solve near the profile, independently of a distant interval midpoint
            // and the sweep caps. A long bounded fiber query can lose a valid root
            // near its end. The positive control hull encloses every generator
            // point, so this short line still searches every possible root.
            let source_fibers = if sweep_parallel_to_plane {
                let line_data = match line.kind() {
                    CurveKind::Line(l) => {
                        let data = l.canonical();
                        Some((data.point, data.vector))
                    }
                    _ => line.is_line(k, 0, tol)?,
                };
                let Some((line_origin, line_direction)) = line_data else {
                    return Ok(ExtrusionIntersection::needs_more());
                };
                let Some((length, direction)) = line_direction.length_and_unit() else {
                    return Ok(ExtrusionIntersection::needs_more());
                };
                if !length.is_finite() {
                    return Ok(ExtrusionIntersection::needs_more());
                }
                let Some(hull) = gen.piece_hull_points(&gen_curve_nurb_ivl) else {
                    return Ok(ExtrusionIntersection::needs_more());
                };
                let norm1 = |p: Point3| p.x.abs() + p.y.abs() + p.z.abs();
                let Some(&(reference, _)) = hull.first() else {
                    return Ok(ExtrusionIntersection::needs_more());
                };
                let shift = (reference - line_origin).dot(direction);
                if !shift.is_finite() {
                    return Ok(ExtrusionIntersection::needs_more());
                }
                // Any computed shift defines a point on the supporting line.
                // Fused affine coordinates avoid large-product cancellation:
                // their rounding depends on the nearby result, not marker ends.
                let origin = Point3::new(
                    direction.x.mul_add(shift, line_origin.x),
                    direction.y.mul_add(shift, line_origin.y),
                    direction.z.mul_add(shift, line_origin.z),
                );
                if !norm1(origin).is_finite() {
                    return Ok(ExtrusionIntersection::needs_more());
                }
                let mut radius = 0.0_f64;
                for (p, error) in hull {
                    if !norm1(p).is_finite() || !error.is_finite() || error < 0.0 {
                        return Ok(ExtrusionIntersection::needs_more());
                    }
                    radius = radius.max(
                        norm1(p - origin) + 3.0 * error + gamma(16) * (norm1(p) + norm1(origin)),
                    );
                }
                radius = (radius + 1.0) * (1.0 + gamma(16));
                if !radius.is_finite() {
                    return Ok(ExtrusionIntersection::needs_more());
                }
                let query_tol = tol + gamma(32) * (norm1(origin) + radius + shift.abs());
                if !query_tol.is_finite() {
                    return Ok(ExtrusionIntersection::needs_more());
                }
                let fiber = Curve::from(crate::curve::line::Line::bounded(
                    origin,
                    direction,
                    &Extent1d::from_min_max(-radius, radius),
                    &crate::curve::line::BoundedLineOptions::default(),
                ));
                let roots = gen.global_curve_intersect::<NoObject>(
                    k,
                    &gen_curve_nurb_ivl,
                    &fiber,
                    &fiber.natural_interval(),
                    query_tol,
                    &CurveIntersectOptions::default(),
                )?;
                let mut witnesses = Vec::new();
                for root in roots.as_slice() {
                    // A coincident range is a continuum of source fibers; a
                    // single endpoint cannot certify its swept coverage.
                    if root.solution_type == SolutionType::RangeOfValues {
                        return Ok(ExtrusionIntersection::needs_more());
                    }
                    let Some(&t) = root.start.parameters.first() else {
                        return Ok(ExtrusionIntersection::needs_more());
                    };
                    if gen_curve_nurb_ivl.contains_value(t, 0.0) {
                        let Some(error) = gen.point_error_bound(t) else {
                            return Ok(ExtrusionIntersection::needs_more());
                        };
                        witnesses.push((gen.evaluate_point(k, t)?, error));
                    }
                }
                Some(witnesses)
            } else {
                None
            };

            // classify the 3dCurves against the natural boundaries of this surface (for
            // trimming)
            let mut classification =
                CurveClassification::with_curve_interval(k, ClassifyHandle::Curve, line_ivl, tol);
            // Split at requested source bounds as well as natural bounds, so
            // midpoint membership represents an entire classification interval.
            let bounded;
            let classification_surface = if sweep_parallel_to_plane
                && !uv_domain.are_equal(&this.natural_uv_domain_with_nurb(k)?, 0.0)
            {
                if !uv_domain.is_contained_by(&this.natural_uv_domain_with_nurb(k)?, 0.0) {
                    return Ok(ExtrusionIntersection::needs_more());
                }
                let mut extrusion = self.clone_exact();
                extrusion.trim_with_domain(k, uv_domain)?;
                bounded = Surface::from(extrusion);
                &bounded
            } else {
                this
            };
            classification_surface.curve_on_classify(
                k,
                ClassifyHandle::Surface,
                &ClassifyGeometry {
                    curve: &line,
                    surface: classification_surface,
                },
                &mut classification,
            )?;

            // for every classification interval in this surface (the line moves to the
            // output with the first whole-curve interval; later copies copy it there)
            let mut line = Some(line);
            let mut moved_to = 0;
            for interval in classification.intervals() {
                // skip intervals outside the surface
                let class = interval.mid.point_class();
                if matches!(class, PointClassType::Unknown | PointClassType::Nothing) {
                    continue;
                }

                let mut interval_fibers = None;
                if let Some(witnesses) = &source_fibers {
                    // Normal projection can label exterior intervals as Surface.
                    // Accept a midpoint only when a generator witness reaches it
                    // inside the actual bounded sweep, allowing evaluation roundoff.
                    let point = line
                        .as_ref()
                        .or_else(|| out.curves_3d.get(moved_to))
                        .ok_or_else(|| {
                            SolidError::surface(
                                OP_PLANE,
                                SurfaceFailure::Defect {
                                    why: MOVED_LINE_LOST,
                                },
                            )
                        })?
                        .evaluate_point(k, interval.interval().mid())?;
                    let Some(caller_sweep) = self.plane_sweep_interval(k, uv_domain) else {
                        return Ok(ExtrusionIntersection::needs_more());
                    };
                    let full_sweep = self.anal_uv_domain.v_interval();
                    let lo = caller_sweep.min().max(full_sweep.min());
                    let hi = caller_sweep.max().min(full_sweep.max());
                    if lo > hi {
                        continue;
                    }
                    let e2 = self.extrusion_vec.dot(self.extrusion_vec);
                    if !e2.is_finite() || e2 <= 0.0 {
                        return Ok(ExtrusionIntersection::needs_more());
                    }
                    let norm1 = |p: Point3| p.x.abs() + p.y.abs() + p.z.abs();
                    let mut accepted = Vec::new();
                    for &(c, error) in witnesses {
                        let v = ((point - c).dot(self.extrusion_vec) / e2).max(lo).min(hi);
                        let q = c + v * self.extrusion_vec;
                        let roundoff = 3.0 * error
                            + gamma(32)
                                * (norm1(point) + norm1(c) + v.abs() * norm1(self.extrusion_vec));
                        let distance = (point - q).length();
                        if !distance.is_finite() || !roundoff.is_finite() {
                            return Ok(ExtrusionIntersection::needs_more());
                        }
                        if distance <= tol + roundoff {
                            accepted.push((c, error));
                        }
                    }
                    if accepted.is_empty() {
                        continue;
                    }
                    interval_fibers = Some((accepted, Extent1d::from_min_max(lo, hi)));
                }

                // add interval to output
                let mut ivl = *interval.interval();

                // Move the whole line once; otherwise trim a copy.
                let curve = if ivl.are_equal(&line_ivl, EFF_ZERO) {
                    match line.take() {
                        Some(l) => {
                            moved_to = out.curves_3d.len();
                            l
                        }
                        None => out
                            .curves_3d
                            .get(moved_to)
                            .ok_or_else(|| {
                                SolidError::surface(
                                    OP_PLANE,
                                    SurfaceFailure::Defect {
                                        why: MOVED_LINE_LOST,
                                    },
                                )
                            })?
                            .clone(),
                    }
                } else {
                    let source = line
                        .as_ref()
                        .or_else(|| out.curves_3d.get(moved_to))
                        .ok_or_else(|| {
                            SolidError::surface(
                                OP_PLANE,
                                SurfaceFailure::Defect {
                                    why: MOVED_LINE_LOST,
                                },
                            )
                        })?;
                    let mut curve = source.copy(k)?;
                    ignore_status(curve.trim(k, &mut ivl, TrimMode::Notify))?;
                    curve
                };
                if let Some((witnesses, sweep)) = interval_fibers {
                    let Some(bound) =
                        curve_source_deviation(&curve, &witnesses, self.extrusion_vec, sweep)
                    else {
                        return Ok(ExtrusionIntersection::needs_more());
                    };
                    deviation = deviation.max(bound);
                }
                out.curves_3d.push(curve);
                out.curve_types.push(TsectCurveType::Crossing);
            }
        }
        // When GenCurve is planar with an independent sweep direction
        // and crPlane and plane containing GenCurve are parallel
        // Then,
        //   XSect = translated copy of sweptCurve
        else if matches!(
            self.orientation,
            CurveOrientType::Perpendicular | CurveOrientType::Independent
        ) && self.curve_vec.is_parallel_to(plane_normal, ang_tol)
        {
            // get param along Extrusion Vector where InputPlane intersects
            // ExtrusionVector (AngleBetween's status ignored: 0 on failure)
            let dist_center_base_to_plane = (plane_origin - self.origin).dot(self.curve_vec);
            let angle_rad = self
                .curve_vec
                .angle_between(self.extrusion_vec)
                .unwrap_or(0.0);
            let dist_along_extrusion = dist_center_base_to_plane * det::cos(angle_rad);
            let param_along_extrusion = dist_along_extrusion / self.extrusion_vec.length();

            // get extrusionSurface's sweep interval
            let orig_ivl = self.anal_uv_domain.v_interval();

            // snap nearby distanceValues to extrusion begin / end position (the
            // snapped value is not read again), skip planes outside of the
            // extrusion domain
            let snapped = (param_along_extrusion - orig_ivl.min()).abs() < tol
                || (param_along_extrusion - orig_ivl.max()).abs() < tol;
            if !snapped && !orig_ivl.contains_value(param_along_extrusion, 0.0) {
                return Ok(out); // No intersections
            }

            // intersectionCurve = sweptCurveCopy projected to the plane along the
            // extrusion vector (status ignored upstream, which then reads the curve)
            let proj_curve = gen_base(gen)?.create_plane_projection(
                crate::nurbs::b_spline_curve::ProjectionType::Parallel,
                plane_origin,
                plane_normal,
                self.extrusion_vec,
            )?;

            // get plane and intersection curve bounding boxes (statuses ignored: a
            // failed box stays initialised)
            // (bExpandPosBoxesByZoneTol3d defaults to TRUE)
            let plane_req = SurfaceBoxRequest {
                pseudo: true,
                expand_by_zone_tol: true,
                // (the zone tolerance of the plane's face)
                expand_tolerance: plane_owner.expand_tolerance()?,
                ..SurfaceBoxRequest::default()
            };
            let plane_nurb = plane.base_with_nurb()?;
            let mut plane_pbox = ignored(plane_nurb.calculate_bounding_box(
                k,
                &plane.natural_uv_domain(),
                &plane_req,
            ))?
            .and_then(|b| b.pseudo)
            .unwrap_or_default();
            let curve_req = CurveBoxRequest {
                pseudo: true,
                ..CurveBoxRequest::default()
            };
            let curve_pbox = ignored(
                proj_curve.calculate_bounding_box(&proj_curve.natural_interval(), curve_req),
            )?
            .and_then(|b| b.pseudo)
            .unwrap_or_default();

            // only use curves intersecting plane domain
            plane_pbox.expand_absolute(tol);
            if !plane_pbox.are_disjoint(&curve_pbox, None) {
                // trim curves to plane domain (status ignored upstream)
                let proj = Curve::from(proj_curve);
                let curves_3d =
                    ignored(plane.trim_curve_to_plane_domain(k, other_uv_domain, &proj, tol))?
                        .unwrap_or_default();

                // add trim curves to output
                out.curves_3d.extend(curves_3d);
            }
        }
        // when extrusion vec is perpendicular to plane normal
        // - xsect is one or more lines each line generated by sweeping
        //   a plane/GenCurve intersection point.
        else if sweep_parallel_to_plane {
            // get sweptCurve/plane intersection point
            let d = -plane_origin.dot(plane_normal);
            let vecs = [plane_normal];
            let opts = PropertyAnalysisOptions {
                property_value: Some(d),
                opt_vectors: &vecs,
                want_comb: false,
                handle: Some(GenHandle {
                    ivl: gen.natural_interval(),
                }),
            };
            let solutions = gen
                .global_property_analysis(
                    k,
                    &gen.natural_interval(),
                    CurvePropertyType::PlaneIntersection,
                    tol,
                    &opts,
                )?
                .solutions;
            let sols = solutions.as_slice();

            let is_closed = gen.is_closed(k, &gen_curve_nurb_ivl, 0.0)?;

            // for every SweptCurve/Plane intersection: a range is a Surf/Surf
            // coincidence. Not upstream (which hands it to the general intersection,
            // whose answer depends on its tolerance): the coincident patch's boundary,
            // when certified in the plane (else the general intersection as upstream).
            let first_param = |p: &[f64]| p.first().copied().unwrap_or(f64::NAN);
            let ranges: Vec<(f64, f64)> = sols
                .iter()
                .filter(|s| s.solution_type == SolutionType::RangeOfValues)
                .map(|s| {
                    (
                        first_param(&s.start.parameters),
                        first_param(&s.end.parameters),
                    )
                })
                .collect();
            // the point solutions outside the ranges (all of them without a range)
            let in_range = |t: f64| {
                ranges
                    .iter()
                    .any(|&(a, b)| a.min(b) - EFF_ZERO_PARAM <= t && t <= a.max(b) + EFF_ZERO_PARAM)
            };
            let mut sols: Vec<_> = sols
                .iter()
                .filter(|s| {
                    s.solution_type != SolutionType::RangeOfValues
                        && !in_range(first_param(&s.start.parameters))
                })
                .collect();

            let points: Vec<f64> = sols
                .iter()
                .map(|s| first_param(&s.start.parameters))
                .collect();
            let mut patch = None;
            if !ranges.is_empty() {
                let inputs = PatchInputs {
                    gen,
                    extrusion_vec: self.extrusion_vec,
                    gen_ivl: gen_curve_nurb_ivl,
                    gen_closed: is_closed,
                    v_ivl: if self.swap_uv {
                        uv_domain.u_interval()
                    } else {
                        uv_domain.v_interval()
                    },
                    plane,
                    plane_domain: *other_uv_domain,
                    tol,
                };
                let Some(p) = coincident_patch(k, &inputs, &ranges, &points)? else {
                    // Some Surf/Surf coincidence - handle it at a higher level
                    out.needs_more_intersections = true;
                    return Ok(out);
                };
                // (the point solutions inside the ranges the patch extends over are
                // part of it)
                sols.retain(|s| {
                    let t = first_param(&s.start.parameters);
                    !p.ranges
                        .iter()
                        .any(|&(a, b)| a - EFF_ZERO_PARAM <= t && t <= b + EFF_ZERO_PARAM)
                });
                patch = Some(p);
            }
            // arrive here for the PointSolutions

            // for every SweptCurve/Plane point intersection - build, trim and if
            // nonNULL, output a line
            let mut last_tangent = false;
            let mut last_crv_pt = Vec3::UNDEF;
            let mut first_crv_pt: Option<Point3> = None;
            for (ii, sol) in sols.iter().enumerate() {
                // create line segment intersection curve (Evaluate's status ignored
                // upstream, which then reads the points)
                let crv_pt = gen.evaluate(k, sol.start.parameters[0], 1, true, true)?;
                let (Some(&pt0), Some(&pt1)) = (crv_pt.first(), crv_pt.get(1)) else {
                    return Err(SolidError::surface(
                        OP_PLANE,
                        SurfaceFailure::Defect {
                            why: "the generator's evaluation with one derivative returned \
                                  fewer than two entries, though it returns the point and \
                                  its tangent",
                        },
                    ));
                };
                let crv = match self.create_directrix_from_point(k, pt0, EFF_ZERO_SQRT) {
                    Ok(c) => c,
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    Err(_) => continue, // pCrv stays NULL
                };
                let mut crv = crv;

                // trim line control Points to plane
                let nurb = crv.get_or_create_gw_nurb()?;
                let (Some(&pw0), Some(&pw1)) = (nurb.cpts().first(), nurb.cpts().get(1)) else {
                    return Err(SolidError::surface(
                        OP_PLANE,
                        SurfaceFailure::Defect {
                            why: "the directrix line's NURB has fewer than two control \
                                  points, though a line's NURB has exactly two",
                        },
                    ));
                };
                let start_pt = to_euclid(pw0);
                let end_pt = to_euclid(pw1);
                let Some((mut start_pt, mut end_pt)) =
                    plane.trim_plane_line_to_plane_domain(other_uv_domain, start_pt, end_pt, tol)
                else {
                    // only use curves that intersect plane domain
                    continue;
                };

                // get trimmed xsectCurve length
                let length = start_pt.distance(end_pt);

                // turn short curves into degenerate ones by snapping endPoints
                if length < tol {
                    // make a degenerate line
                    start_pt = (start_pt + end_pt) / 2.0;
                    end_pt = start_pt;
                }

                // Trim the curve definition - move control points
                let nurb = crv.get_or_create_gw_nurb()?;
                let cpts = nurb.cpts_mut();
                if let Some(p) = cpts.get_mut(0) {
                    copy_xyz(start_pt, p);
                }
                if let Some(p) = cpts.get_mut(1) {
                    copy_xyz(end_pt, p);
                }

                // classify the solution - crossing or tangent
                let crv_speed = pt1.length();
                let scaled_zero = EFF_ZERO * (1.0 + crv_speed.max(pt0.max_dimension()));
                let angle_tol = deg2rad(2.0);
                let tangent = crv_speed > scaled_zero
                    && (pt1 / crv_speed).is_perpendicular_to(plane_normal, angle_tol);

                // cheesy heuristic - GlobalPropertyAnalysis returns multiple close hits
                // for a single tangent intersection and intersections on closed seam
                // boundaries; the solutions are sorted by param value - so just save
                // the best one.
                if ii > 0 {
                    let value = sol.start.solution_value;
                    // remove multiple solutions due to tangent points
                    if tangent && last_tangent && last_crv_pt.distance(pt0) < tol {
                        let prev = sols.get(ii - 1).map_or(0.0, |s| s.start.solution_value);
                        if value < prev {
                            // replace the last saved solution with this solution
                            out.curves_3d.pop();
                            out.curve_types.pop();
                        } else {
                            // don't save this solution
                            continue;
                        }
                    }
                    // remove multiple solutions due to close curve start/end hits
                    // (the other end of the seam)
                    else if is_closed && first_crv_pt.is_some_and(|f| f.distance(pt0) < tol) {
                        let first = sols.first().map_or(0.0, |s| s.start.solution_value);
                        if value < first {
                            // replace the first saved solution with this solution
                            if !out.curves_3d.is_empty() {
                                out.curves_3d.remove(0);
                            }
                            if !out.curve_types.is_empty() {
                                out.curve_types.remove(0);
                            }
                        } else {
                            // don't save this solution
                            continue;
                        }
                    }
                }

                // prepare for next iteration
                last_tangent = tangent;
                last_crv_pt = pt0;
                if ii == 0 {
                    first_crv_pt = Some(pt0);
                }

                // add curve to ouput
                let curve_type = if crv.is_degenerate(k, EFF_ZERO, None)? {
                    TsectCurveType::Touching
                } else if tangent {
                    TsectCurveType::Tangent
                } else {
                    TsectCurveType::Crossing
                };
                out.curves_3d.push(Curve::from(crv));
                out.curve_types.push(curve_type);
            }

            // the coincident patches' boundaries (not upstream)
            if let Some(p) = patch {
                // The patch certificate covers profile residual and boundary rounding;
                // add sweep drift even when clipping makes every side on the plane.
                let bound = (p.deviation + sweep_displacement) * (1.0 + gamma(1));
                patch_output = Some((out.curves_3d.len(), bound));
                for (c, t) in p.curves {
                    out.curves_3d.push(c);
                    out.curve_types.push(t);
                }
            }
        } else {
            // this is not a special case intersection:
            //  plane cuts through SurfOfExtrusion at an angle,
            out.needs_more_intersections = true;
            return Ok(out);
        }

        // Retain the source profile certificate as well as the residual of the
        // constructed curves: plane-domain sides can be offset from the extrusion.
        if sweep_parallel_to_plane {
            for curve in &out.curves_3d {
                let Some(bound) = plane.curve_deviation(curve) else {
                    return Ok(ExtrusionIntersection::needs_more());
                };
                deviation = deviation.max(bound);
            }
        }

        // set output
        let cnt = out.curves_3d.len();
        for (ii, crv) in out.curves_3d.iter().enumerate() {
            out.surface1_uv_curves.push(None);
            out.surface2_uv_curves.push(None);
            // Line solutions have already added the curve types
            if cnt != out.curve_types.len() {
                let t = if crv.is_degenerate(k, EFF_ZERO, None)? {
                    TsectCurveType::Touching
                } else {
                    TsectCurveType::Crossing
                };
                out.curve_types.push(t);
            }
            let deviation = patch_output
                .filter(|(start, _)| ii >= *start)
                .map_or(deviation, |(_, bound)| deviation.max(bound));
            out.deviations.push(deviation);
        }

        // all done
        Ok(out)
    }
}
