// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_extrusion::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::p2::*;
pub(crate) use ::solidcore_geometry6::surface::surf_of_extrusion::p2::*;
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
use super::plane_patch::curve_source_deviation;
use super::plane_patch::generator_crosses_plane;
use super::plane_patch::generator_in_plane;
use super::plane_patch::PatchInputs;

/// Methods of [`SurfOfExtrusion`] that need more than its own crate has.
pub trait SurfOfExtrusionInGeometry9Part2: Sized {
    fn plane_sweep_interval(&self, k: &Kernel, uv_domain: &Extent2d) -> Option<Extent1d>;
    fn plane_sweep_displacement(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        normal: Vec3,
    ) -> Option<f64>;
    fn check_empty_plane_fallback(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        plane: &Plane,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<()>;
    fn intersect_with_cylinder(
        &self,
        k: &Kernel,
        cylinder: &Cone,
        approx_tol_3d: Option<f64>,
    ) -> Result<ExtrusionIntersection>;
    fn intersect_with_surf_of_extrusion(
        &self,
        k: &Kernel,
        other: &Self,
        approx_tol_3d: Option<f64>,
    ) -> Result<ExtrusionIntersection>;
    #[allow(clippy::too_many_arguments)]
    fn intersect_generators_with(
        &self,
        k: &Kernel,
        tol: f64,
        other_gen: Option<&Curve>,
        other_vec: Vec3,
        other_ivl: &Extent1d,
        out: &mut ExtrusionIntersection,
        op: &'static str,
    ) -> Result<bool>;
    fn is_nurb_surface_surf_of_extrusion(
        k: &Kernel,
        test_surface: &BSplineSurface,
        tolerance_scale: f64,
    ) -> Result<Option<Self>>;
    fn trim_with_domain(&mut self, k: &Kernel, new_nurb_uv_domain: &Extent2d) -> Result<()>;
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
}

impl SurfOfExtrusionInGeometry9Part2 for SurfOfExtrusion {
    /// Maps only the sweep coordinate, including for a lazy associated NURB.
    fn plane_sweep_interval(&self, k: &Kernel, uv_domain: &Extent2d) -> Option<Extent1d> {
        let natural = self.base_with_nurb(k).ok()?.natural_uv_domain();
        let (caller, nurb) = if self.swap_uv {
            (uv_domain.u_interval(), natural.u_interval())
        } else {
            (uv_domain.v_interval(), natural.v_interval())
        };
        if !nurb.length().is_finite() || nurb.length() <= 0.0 {
            return None;
        }
        let full = self.anal_uv_domain.v_interval();
        let a = full.evaluate((caller.min() - nurb.min()) / nurb.length());
        let b = full.evaluate((caller.max() - nurb.min()) / nurb.length());
        (a.is_finite() && b.is_finite()).then(|| Extent1d::from_min_max(a.min(b), a.max(b)))
    }

    /// Bounds normal drift over both the directrix and caller patch intervals.
    fn plane_sweep_displacement(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        normal: Vec3,
    ) -> Option<f64> {
        let caller = self.plane_sweep_interval(k, uv_domain)?;
        let full = self.anal_uv_domain.v_interval();
        let ends = [caller.min(), caller.max(), full.min(), full.max()];
        if ends.iter().any(|v| !v.is_finite()) {
            return None;
        }
        let max_param = ends.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
        // A swept point differs from its generator point by v E. Enclose the
        // dot product and multiplication without subtracting large plane equations.
        let e = self.extrusion_vec;
        let dot_err =
            gamma(5) * ((normal.x * e.x).abs() + (normal.y * e.y).abs() + (normal.z * e.z).abs());
        let bound = (normal.dot(e).abs() + dot_err) * max_param * (1.0 + gamma(2));
        bound.is_finite().then_some(bound)
    }

    fn check_empty_plane_fallback(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        plane: &Plane,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<()> {
        let Some(gen) = self.gen_curve() else {
            return Ok(());
        };
        let gen_ivl = if self.swap_uv {
            uv_domain.v_interval()
        } else {
            uv_domain.u_interval()
        };
        if approx_tol_3d.is_some_and(|t| approx_tol3d(k, t) == 0.0)
            && self
                .extrusion_vec
                .is_perpendicular_to(plane.position().z_axis(), EFF_ZERO_SQRT)
            && self
                .plane_sweep_displacement(k, uv_domain, plane.position().z_axis())
                .is_some_and(|drift| drift > 0.0)
            && uv_domain.are_equal(&self.base.natural_uv_domain(), 0.0)
            && gen_ivl.are_equal(&gen.natural_interval(), 0.0)
            && self.anal_uv_domain.v_interval().contains_value(0.0, 0.0)
            && generator_crosses_plane(gen, self.extrusion_vec, plane, other_uv_domain)
        {
            return Err(SolidError::surface(
                OP_GLOBAL,
                SurfaceFailure::Defect {
                    why: "the plane special case declined and its general fallback returned \
                          no curve, though the generator's end signs prove it crosses the \
                          plane and the drift bound at zero tolerance rules out the parallel \
                          case",
                },
            ));
        }
        Ok(())
    }

    /// The intersection with the cone `cylinder` when its radii agree within
    /// `SM_EFF_ZERO * (1 + max radius)` (`IntersectWithCylinder`): the generators'
    /// intersection of [`intersect_generators`] with the cylinder's bottom iso circle
    /// swept along its axis over its heights (lines along a cylinder axis parallel to
    /// the extrusion). Otherwise, and for an axis not parallel to the extrusion, the
    /// general intersection is needed. The tolerance is `approx_tol_3d`
    /// (`SM_EFF_ZERO_SQRT` without).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` when the iso circle could not be made for a parallel
    /// axis (upstream dereferences `NULL`), and when this surface has none;
    /// [`SolidError::Unported`] and [`SolidError::InvalidInput`] of
    /// [`intersect_generators`] (its other failures are ignored as upstream).
    fn intersect_with_cylinder(
        &self,
        k: &Kernel,
        cylinder: &Cone,
        approx_tol_3d: Option<f64>,
    ) -> Result<ExtrusionIntersection> {
        // locals
        let other_bot_radius = cylinder.bot_radius();
        let other_top_radius = cylinder.top_radius();

        // no work - other surface not a rectilinear cylinder:
        let radius_diff_tolerance = EFF_ZERO * (1.0 + other_bot_radius.max(other_top_radius));
        if (other_bot_radius - other_top_radius).abs() > radius_diff_tolerance {
            return Ok(ExtrusionIntersection::needs_more());
        }

        // pick tolerance
        let tol = approx_tol_3d.map_or(EFF_ZERO_SQRT, |t| approx_tol3d(k, t));

        // otherCylinderSurface locals
        let other_position = cylinder.rev().position();
        let other_origin = other_position.origin();
        let other_z_axis = other_position.z_axis();
        let other_ivl = Extent1d::from_min_max(cylinder.bot_height(), cylinder.top_height());
        let other_axis_segment_start_point = other_origin + other_ivl.min() * other_z_axis;
        // (CreateIsoCircleFromPoint's status ignored: the circle stays NULL)
        let other_gen_curve =
            match cylinder.create_iso_circle_from_point(k, other_axis_segment_start_point, tol) {
                Ok(c) => c,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => None,
            };

        // compute intersections based on overlap of extrusion lines that coalign from
        // the GenCurves
        let mut out = ExtrusionIntersection::default();
        out.needs_more_intersections = self.intersect_generators_with(
            k,
            tol,
            other_gen_curve.as_ref(),
            other_z_axis,
            &other_ivl,
            &mut out,
            OP_CYL,
        )?;

        // for every intersection found - finish the outputs
        out.finish_null_outputs();
        Ok(out)
    }

    /// The intersection with the surface of extrusion `other`
    /// (`IntersectWithSurfOfExtrusion`): the generators' intersection of
    /// [`intersect_generators`] with the other generator swept along its extrusion
    /// over its STEP V interval (lines along parallel extrusions); not parallel
    /// extrusions need the general intersection. The tolerance is `approx_tol_3d`
    /// (`SM_EFF_ZERO_SQRT` without).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for parallel extrusions when `other` has no generator
    /// (upstream dereferences `NULL`), and when this surface has none;
    /// [`SolidError::Unported`] and [`SolidError::InvalidInput`] of
    /// [`intersect_generators`] (its other failures are ignored as upstream).
    fn intersect_with_surf_of_extrusion(
        &self,
        k: &Kernel,
        other: &Self,
        approx_tol_3d: Option<f64>,
    ) -> Result<ExtrusionIntersection> {
        // pick tolerance
        let tol = approx_tol_3d.map_or(EFF_ZERO_SQRT, |t| approx_tol3d(k, t));

        // OtherExtrusionSurface Extrusion Segment
        let other_extrusion_vec = other.extrusion_vector();
        let other_ivl = other.step_uv_domain().v_interval();
        let other_gen_curve = other.gen_curve();

        // compute intersections based on overlap of extrusion lines that coalign from
        // the GenCurves
        let mut out = ExtrusionIntersection::default();
        out.needs_more_intersections = self.intersect_generators_with(
            k,
            tol,
            other_gen_curve,
            other_extrusion_vec,
            &other_ivl,
            &mut out,
            OP_EXT,
        )?;

        // for every intersection found - finish the outputs
        out.finish_null_outputs();
        Ok(out)
    }

    /// `sm_IntersectGenerators(*this, tol, *pOtherGenCurve, ...)` with a generator
    /// that may be `NULL`: dereferenced only past the parallel test.
    #[allow(clippy::too_many_arguments)]
    fn intersect_generators_with(
        &self,
        k: &Kernel,
        tol: f64,
        other_gen: Option<&Curve>,
        other_vec: Vec3,
        other_ivl: &Extent1d,
        out: &mut ExtrusionIntersection,
        op: &'static str,
    ) -> Result<bool> {
        // (sm_IntersectGenerators reads this surface's generator before anything
        // else: upstream dereferences NULL)
        self.gen_or_null(op)?;
        let Some(other_gen) = other_gen else {
            // (sm_IntersectGenerators returns at its parallel test before touching
            // the other generator)
            if !other_vec.is_parallel_to(self.extrusion_vec, crate::math::EFF_ZERO_RAD) {
                return Ok(true);
            }
            return Err(SolidError::surface(
                op,
                SurfaceFailure::SurfaceWithoutGenerator,
            ));
        };
        // (status ignored upstream: every failure comes after sm_IntersectGenerators
        // cleared the needs-more flag, and keeps the curves and types it already
        // added; an Unported callee, or an input upstream would not survive, still
        // propagates)
        match intersect_generators(
            k,
            self,
            tol,
            other_gen,
            other_vec,
            other_ivl,
            Some(&mut out.curves_3d),
            Some(&mut out.curve_types),
        ) {
            Ok(r) => Ok(r.needs_more_intersections),
            Err(e)
                if e.is_unported_or_cancelled()
                    || matches!(
                        e,
                        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. }
                    ) =>
            {
                Err(e)
            }
            Err(_) => Ok(false),
        }
    }

    /// The surface of extrusion whose B-spline surface equals `test_surface`, if it is
    /// one (`IsNurbSurfaceSurfOfExtrusion`): degree 1 with 2 control points in exactly
    /// one direction (the sweep), and the iso curve at the end of the sweep a
    /// translation of the one at its start (control points within `tol =
    /// tolerance_scale * ANALYTIC_TOL_SCALE * SM_EFF_ZERO * (1 + |min corner| + |max
    /// corner|)`, weight ratios too for a rational surface). The generator is the
    /// start iso curve (translated to sweep parameter 0); the extrusion vector spans
    /// one unit of the sweep parameter; the NURB is reparameterised to the test
    /// surface's domain. `None` when the surface is not an extrusion.
    ///
    /// # Errors
    ///
    /// Those of the iso curves, their control polygons and the surface evaluations
    /// (upstream returns the failing status as its boolean), and of the new surface's
    /// construction.
    fn is_nurb_surface_surf_of_extrusion(
        k: &Kernel,
        test_surface: &BSplineSurface,
        tolerance_scale: f64,
    ) -> Result<Option<Self>> {
        // surface locals
        let deg_u = test_surface.degree(SurfParamType::U);
        let deg_v = test_surface.degree(SurfParamType::V);

        // check parameterization
        // - must be deg 1 in just one direction and
        //   have more than 2 control points in the other direction
        // (both linear: a bilinear or plane; neither linear; or a linear direction with
        // more than 2 control points: only 2-CPnt lines)
        let (lin_u, lin_v) = (deg_u == 1, deg_v == 1);
        if lin_u == lin_v
            || (lin_u && test_surface.number_control_points(SurfParamType::U) > 2)
            || (lin_v && test_surface.number_control_points(SurfParamType::V) > 2)
        {
            return Ok(None);
        }

        // surface locals
        let nurb_uv_domain = test_surface.natural_uv_domain();

        // get a domain corner surface point to act as the sweep curve's end point
        let (surf_param, end_param, start_knot, end_knot, swap_uv) = if deg_u == 1 {
            (
                SurfParamType::U,
                nurb_uv_domain.evaluate(1.0, 0.0),
                nurb_uv_domain.min().x, // begin sweep direction Domain Value
                nurb_uv_domain.max().x, // end   sweep direction Domain Value
                true,                   // so that the STEP standard of linear in V is maintained.
            )
        } else {
            (
                SurfParamType::V,
                nurb_uv_domain.evaluate(0.0, 1.0),
                nurb_uv_domain.min().y,
                nurb_uv_domain.max().y,
                false,
            )
        };

        // evaluate domain upper and lower corner surface points and sweep end point
        // (statuses ignored upstream, which then reads the points)
        let mut origin = test_surface.evaluate_point(nurb_uv_domain.min())?;
        let max_pnt = test_surface.evaluate_point(nurb_uv_domain.max())?;
        let line_end = test_surface.evaluate_point(end_param)?;

        // compute a tolerance
        let pt_tol = tolerance_scale
            * ANALYTIC_TOL_SCALE
            * EFF_ZERO
            * (1.0 + origin.max_dimension() + max_pnt.max_dimension());

        // let extrusion vector = sweep line endPoint - begPoint
        let mut extrusion_vec = line_end - origin;
        let extrusion_length = extrusion_vec.length();

        // not an extrusion surface - sweep vector is zero length
        if extrusion_length < EFF_ZERO {
            return Ok(None);
        }

        // build GenCurve = Start of sweep IsoParameter Curve
        let iso_opts = IsoCurveOptions {
            domain: None,
            uv_iso_curve: false,
        };
        let mut gen_curve = test_surface
            .create_iso_parametric_curve(k, surf_param, start_knot, iso_opts)?
            .curve;

        // Get GenCurve locals
        let crv_step_ivl = gen_curve.step_interval();

        // convert GenCurve rational to euclidean
        let (start_ctrl_pts, start_weights) = gen_curve.control_polygon()?;
        let rational = gen_curve.is_rational()?;

        // build EndCurve = End of Sweep IsoParameter Curve
        let end_crv = test_surface
            .create_iso_parametric_curve(k, surf_param, end_knot, iso_opts)?
            .curve;

        // convert EndCurve rational to euclidean
        let (end_ctrl_pts, end_weights) = end_crv.control_polygon()?;

        // test every end curve controlPoint for constant sweep vectors
        let weight = |w: &[f64], i: usize| -> Result<f64> {
            w.get(i).copied().ok_or_else(|| {
                SolidError::surface(
                    OP_IS_NURB,
                    SurfaceFailure::Defect {
                        why: "an iso curve of the rational surface has no weight at a control \
                              point, though a rational net's iso curves carry one at each",
                    },
                )
            })
        };
        for (i, end_pt) in end_ctrl_pts.iter().enumerate() {
            let start_pt = start_ctrl_pts.get(i).ok_or_else(|| {
                SolidError::surface(
                    OP_IS_NURB,
                    SurfaceFailure::Defect {
                        why: "the start iso curve has fewer control points than the end one, \
                              though both are iso curves of one net in the same direction",
                    },
                )
            })?;

            // get sVec = this controlPoint sweep - sweepVector
            let vec = (*end_pt - *start_pt) - extrusion_vec;

            // when any of the EndControlPoints is not a constant sweep of the
            // StartControlPoints this is not a SurfOfExtrusion
            if vec.length() > pt_tol {
                return Ok(None);
            }

            // for rational surfaces also test the weights: the ratio between the
            // weights must be constant
            if rational
                && (weight(&start_weights, i)? * weight(&end_weights, 0)?
                    - weight(&end_weights, i)? * weight(&start_weights, 0)?)
                .abs()
                    > pt_tol
            {
                return Ok(None);
            }
        }

        // surface is an extrusion - build the output surface

        // scale extrusion by the sweep range to match ExtrusionLength and domain ranges
        extrusion_vec /= end_knot - start_knot;

        // UVDomain is not required to start at 0.0 so GenCurve has to be translated
        // to keep AnalUVDomain == NurbUVDomain and to have equivalent evaluations
        if !is_zero(start_knot) {
            let mut shift_rf = Axis2Placement::IDENTITY;
            shift_rf.translate(-start_knot * extrusion_vec);

            // translate (status ignored)
            ignore_status(gen_curve.transform(&shift_rf, None))?;
            origin -= start_knot * extrusion_vec;
        }

        // build new SmSurfOfExtrusion - constructor sets all internal values
        let anal_uv_domain = Extent2d::from_points(
            Point2::new(crv_step_ivl.min(), start_knot),
            Point2::new(crv_step_ivl.max(), end_knot),
        );
        let mut surf = Self::new(
            k,
            Curve::from(gen_curve),
            origin,
            extrusion_vec,
            anal_uv_domain,
            swap_uv,
        )?;

        // reparameterize the NURB so that AnalyticSurface->NurbDomain ==
        // InputSurface->NurbDomain (status ignored)
        ignore_status(surf.reparameterize(k, &test_surface.natural_uv_domain()))?;

        // all done
        Ok(Some(surf))
    }

    /// Trims the surface to the NURB domain `new_nurb_uv_domain` (`TrimWithDomain`):
    /// the analytic domain and the generator follow
    /// ([`Self::update_analytical_domain`], status ignored), then the NURB is rebuilt
    /// and reparameterised to the new domain. Nothing changes when the domain is the
    /// current one (within `SM_EFF_ZERO_PARAM`). A missing NURB is made first
    /// (`GetNaturalUVDomain`, status ignored).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the domain is not inside the natural domain (within
    /// `SM_EFF_ZERO_PARAM`); those of [`Self::make_nurb`] and
    /// [`Self::reparameterize`].
    fn trim_with_domain(&mut self, k: &Kernel, new_nurb_uv_domain: &Extent2d) -> Result<()> {
        // locals (GetNaturalUVDomain makes a missing NURB; its status is ignored)
        if self.base.gw_nurb().is_none() {
            ignore_status(self.make_nurb(k))?;
        }
        let current_nurb_uv_domain = self.base.natural_uv_domain();

        // check input - new trim UV domain must be inside current natural UV domain
        if !new_nurb_uv_domain.is_contained_by(&current_nurb_uv_domain, EFF_ZERO_PARAM) {
            return Err(SolidError::surface(
                OP_TRIM,
                SurfaceFailure::TrimDomainOutside,
            ));
        }

        // no work - new and current domains are same size
        if current_nurb_uv_domain.is_contained_by(new_nurb_uv_domain, EFF_ZERO_PARAM) {
            return Ok(());
        }

        // Update just the analytic domain and the GenCurve (both analytic and NURB)
        // (status ignored)
        ignore_status(self.update_analytical_domain(k, new_nurb_uv_domain))?;

        // Now rebuild the Nurbs surface using the updated analytic domain.
        self.make_nurb(k)?;
        self.reparameterize(k, new_nurb_uv_domain)?;

        // all done
        Ok(())
    }

    /// Reads a surface of extrusion (`ReadFromDB`): the origin, extrusion vector,
    /// analytic domain corners, orientation, swap flag, generator plane point and
    /// vector, then the generator curve (its type header and record), then the
    /// B-spline surface record. An analytic domain with `min > max` is not set (the
    /// empty surface's domain stays).
    ///
    /// # Errors
    ///
    /// Those of the stream reads, of `SmCurve::ReadFromDB` and of
    /// `SmBSplineSurface::ReadFromDB`; `InvalidInput` for an orientation code outside
    /// `SmCurveOrientType`, a generator not derived from `SmBSplineCurve`, or an ASCII
    /// curve type header that could not be read.
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        // init output object
        let mut surf = Self::empty();

        // locals
        let mut orig = Vec3::ZERO;
        let mut extrusion_vec = Vec3::ZERO;
        let mut anal_min = Point2::ZERO;
        let mut anal_max = Point2::ZERO;
        let mut orientation: u64 = 0;
        let mut swap_uv = false;
        let mut curve_point = Vec3::ZERO;
        let mut curve_vec = Vec3::ZERO;

        // file type
        let ascii = db.file_type() == FileType::Ascii;
        if ascii {
            let dbl = |db: &mut DatabaseReader, slot: &mut f64| {
                if let Some(v) = db.in_stream_mut().and_then(InputStream::extract_double) {
                    *slot = v;
                }
            };
            dbl(db, &mut orig.x);
            dbl(db, &mut orig.y);
            dbl(db, &mut orig.z);
            db.go_to_next_line();
            dbl(db, &mut extrusion_vec.x);
            dbl(db, &mut extrusion_vec.y);
            dbl(db, &mut extrusion_vec.z);
            db.go_to_next_line();

            dbl(db, &mut anal_min.x);
            dbl(db, &mut anal_min.y);
            dbl(db, &mut anal_max.x);
            dbl(db, &mut anal_max.y);
            db.go_to_next_line();

            if let Some(v) = db.in_stream_mut().and_then(InputStream::extract_ulong) {
                orientation = v;
            }
            db.go_to_next_line();
            if let Some(v) = db.in_stream_mut().and_then(InputStream::extract_int) {
                swap_uv = v != 0;
            }
            db.go_to_next_line();

            dbl(db, &mut curve_point.x);
            dbl(db, &mut curve_point.y);
            dbl(db, &mut curve_point.z);
            db.go_to_next_line();
            dbl(db, &mut curve_vec.x);
            dbl(db, &mut curve_vec.y);
            dbl(db, &mut curve_vec.z);
            db.go_to_next_line();
        } else {
            orig.x = db.read_double()?;
            orig.y = db.read_double()?;
            orig.z = db.read_double()?;

            extrusion_vec.x = db.read_double()?;
            extrusion_vec.y = db.read_double()?;
            extrusion_vec.z = db.read_double()?;

            anal_min.x = db.read_double()?;
            anal_min.y = db.read_double()?;
            anal_max.x = db.read_double()?;
            anal_max.y = db.read_double()?;

            orientation = db.read_ulong()?;

            swap_uv = db.read_boolean()? != 0;

            curve_point.x = db.read_double()?;
            curve_point.y = db.read_double()?;
            curve_point.z = db.read_double()?;

            curve_vec.x = db.read_double()?;
            curve_vec.y = db.read_double()?;
            curve_vec.z = db.read_double()?;
        }

        // base curve
        if ascii {
            db.go_to_next_line();
        }
        let header = db.read_type(true)?;
        let gen_type = header
            .type_code
            .ok_or(SolidError::invalid_input(OP_READ, "curve type not read"))?;
        let gen_dim = header.dim.ok_or(SolidError::invalid_input(
            OP_READ,
            "curve dimension not read",
        ))?;
        let gen_curve = Curve::read_from_db(k, gen_type, db, gen_dim, version)?;
        if gen_base(&gen_curve).is_err() {
            return Err(SolidError::invalid_input(
                OP_READ,
                "generator is not a kind of SmBSplineCurve",
            ));
        }

        // load the analytic
        surf.gen_curve = Some(gen_curve);
        surf.origin = orig;
        surf.extrusion_vec = extrusion_vec;
        // (SetMinMax's status ignored: an inverted domain is not set)
        let _ = surf.anal_uv_domain.set_min_max(anal_min, anal_max);
        surf.orientation = orientation_from_code(orientation)?;
        surf.swap_uv = swap_uv;
        surf.set_curve_point(curve_point);
        surf.set_curve_vec(curve_vec);

        // read the parent object
        surf.base = BSplineSurface::read_from_db(db, version)?;

        // all done
        Ok(surf)
    }
}
