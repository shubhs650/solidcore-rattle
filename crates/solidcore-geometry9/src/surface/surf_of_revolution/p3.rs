// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmSurfOfRevolution`, part 3: copying, reparameterisation, the STEP to NURB
//! parameter conversion, the fast point drop, the intersections with other surfaces
//! of revolution (and cones and spheres) about the same axis, the rebuild of the
//! analytic data from a modified NURB, the transform, the analytic domain update
//! after a NURB trim and the database reader.
//!
//! Upstream: `source/SMLib/src/SmSurfOfRevolution.cpp`,
//! `source/SMLib/inc/SmSurfOfRevolution.h`.
//!
//! | Rust                                                     | Upstream                                     |
//! |----------------------------------------------------------|----------------------------------------------|
//! | [`SurfOfRevolution::copy`]                               | `Copy`                                       |
//! | [`SurfOfRevolution::reparameterize`]                     | `Reparameterize`                             |
//! | [`SurfOfRevolution::make_nurb_with_sweep_params`]        | `MakeNurbWithSweepParams` (co-ported in `p1`) |
//! | [`SurfOfRevolution::convert_uv_from_step_to_nurbs`]      | `ConvertUVFromSTEPToNURBS`                   |
//! | [`SurfOfRevolution::drop_point_fast`]                    | `DropPointFast`                              |
//! | [`SurfOfRevolution::intersect_with_cone`]                | `IntersectWithCone`                          |
//! | [`SurfOfRevolution::intersect_with_sphere`]              | `IntersectWithSphere`                        |
//! | [`SurfOfRevolution::intersect_with_surf_of_revolution`], [`Revolved`] | `IntersectWithSurfOfRevolution` |
//! | [`SurfOfRevolution::rebuild_step_from_nurb_parameters`]  | `RebuildSTEPFromNURBParameters`              |
//! | [`SurfOfRevolution::transform`]                          | `Transform`                                  |
//! | [`SurfOfRevolution::update_analytical_domain`]           | `UpdateAnalyticalDomain`                     |
//! | [`SurfOfRevolution::read_from_db`]                       | `ReadFromDB`                                 |
//! | [`SurfOfRevolution::convert_domain_from_nurbs_to_step`]  | `SmSurface::ConvertDomainFromNURBSToSTEP` (body in `surface::surface::p1`) |
//!
//! Deviations:
//! - **Arguments.** Out-params become return values; `SmContext` arguments, the
//!   arguments upstream marks `NotUsed` (`IntersectWithSurfOfRevolution`'s edge flags
//!   and angle tolerance) and the `Notify` calls are dropped. The intersections return
//!   [`SurfaceIntersection`] (the null UV curves upstream appends are `None`) and
//!   whether the general intersector is needed. `DropPointFast` names the surface in
//!   its solutions by the caller's handle `this` (upstream: the `this` pointer).
//! - **Cones and spheres.** `SmCone` and `SmSphere` derive from `SmSurfOfRevolution`
//!   and are not ported yet; the intersections take the other surface through the
//!   [`Revolved`] trait (its `SmSurfOfRevolution` part and its virtual
//!   `ConvertDomainFromNURBSToSTEP`), which those kinds implement when ported.
//! - **Virtual iso curves.** The polar-converter rebuilds reach upstream's virtual
//!   `CreateIsoParametricCurve` through a `SweepIsoFn` (as in `p1`): `Transform` has
//!   a crate-private `transform_using` that a derived class (`SmTorus`) calls with
//!   its override.
//! - **Generator owner.** As in `p1`, the generator has no owner: its owner-driven
//!   reparameterisation (`AdjustSTEPInterval` of an analytic generator making its NURB
//!   on `GetGenDirParamExtent`) is not applied in `UpdateAnalyticalDomain`, and
//!   `EditParameterization` of an ellipse generator gets no owner.
//! - **Statuses.** Calls whose status upstream ignores keep upstream's values, except
//!   that [`SolidError::Unported`] always propagates and a failure whose output
//!   upstream would read uninitialised (a failed generator evaluation, an empty
//!   reference frame) is returned. `ConvertUVFromSTEPToNURBS` returns the errors of
//!   the calls upstream checks with `SER` (upstream then leaves its output at the
//!   STEP input).
//! - **`ReadFromDB`** always builds a new surface (the "fill the surface passed in"
//!   branch has no counterpart; the unused type argument is dropped). An ASCII value
//!   whose extraction fails at the stream sentry (upstream: uninitialised) is
//!   [`SolidError::InvalidInput`], as is a generator not derived from
//!   `SmBSplineCurve` (upstream casts it). The converter's stored sweep circle is read
//!   with [`PolarConversion::read_from_db_with_curve`]. The reader counts one nesting
//!   level ([`DatabaseReader::enter_nested`]).
//! - **Unported callees.** `SmSurface::LocalPointSolve` (unit `surface.surface_p5`) for
//!   the conversions without exact polar conversion (`ConvertUVFromSTEPToNURBS` without
//!   a polar converter, `DropPointFast` with an inexact angle) and
//!   `ConvertUVFromNURBSToSTEP` without exact conversion (`p1`) return
//!   [`SolidError::Unported`].
//! - **Zone tolerance.** The bounding box of `IntersectWithSurfOfRevolution` without
//!   approximation tolerance is the NURB's (the inherited
//!   `SmBSplineSurface::CalculateBoundingBox`); the NURB has no owner, so its zone
//!   tolerance expansion finds no face (`GetFace()` is `NULL`), as for a surface of
//!   revolution outside a face upstream.
//! - **Coaxial faces in contact** (not upstream, #15049). Where both surfaces are faces'
//!   (`revolved_contact_tol`), the generators of `intersect_revolved_into` are intersected
//!   at the contact tolerance, so generators a hair less than tangent touch at one point
//!   and the surfaces along one circle; bare surfaces keep upstream's crossings.
//! - **One circle at a closed generator's seam** (not upstream). The generator intersection
//!   reports a meeting at the seam of a closed generator at both of its ends;
//!   `intersect_revolved_into` makes one circle for each point of this surface's generator
//!   (its closed interval's two ends being one point), so a torus touching a coaxial
//!   cylinder along its outer equator gives one tangent circle there in either order, not
//!   two on top of each other.
pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::p3::*;
pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p3::*;
pub(crate) use ::solidcore_geometry7::surface::surf_of_revolution::p3::*;
pub(crate) use ::solidcore_geometry8::surface::surf_of_revolution::p3::*;
use crate::methods::*;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p4::is_degenerate_base;
use crate::curve::curve::p5::local_property_analysis;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions, PolarConversion};
use crate::curve::iso_curve::IsoCurve;
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{line_point_distance, StartPlanePoint};
use crate::geom::global_solver::{
    GlobalSolve, GlobalSolver, OperationCategory, SolutionRequested, SolverOperation,
};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::{are_same, contact_tol_3d, is_degenerate_curve};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, IsoCurveOptions, SurfParamType,
};
use crate::nurbs::geom::Rectangle;
use crate::nurbs::srf_basic::Direction;
use crate::surface::surface::p2::{Surface, SurfaceIntersection, TsectCurveType};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

use super::p1::{
    gen_adjust_step_interval, gen_base, gen_base_mut, gen_with_out_of_bounds, not_b_spline,
    SurfOfRevolution, SweepIsoFn, OP_GEN,
};

fn set_trimmed_generator_intervals(
    k: &Kernel,
    gen: &mut Curve,
    step: &Extent1d,
    nurb: &Extent1d,
) -> Result<()> {
    gen_adjust_step_interval(k, gen, step)?;
    let base = gen_base_mut(gen).ok_or_else(not_b_spline)?;
    ignore_status(base.scale_knot_vector(nurb.min(), nurb.max()))
}

/// A surface derived from `SmSurfOfRevolution` (the plain surface, and `SmCone` /
/// `SmSphere` / `SmTorus` once ported), as the other operand of the intersections.
pub trait Revolved {
    /// The `SmSurfOfRevolution` part of the surface.
    fn as_surf_of_revolution(&self) -> &SurfOfRevolution;

    /// The STEP domain of the NURB domain `nurb_domain`
    /// (`ConvertDomainFromNURBSToSTEP`, through the surface's virtual
    /// `ConvertUVFromNURBSToSTEP`).
    ///
    /// # Errors
    ///
    /// Those of the kind's conversion.
    fn convert_domain_from_nurbs_to_step(
        &self,
        k: &Kernel,
        nurb_domain: &Extent2d,
    ) -> Result<Extent2d>;
}

impl Revolved for SurfOfRevolution {
    fn as_surf_of_revolution(&self) -> &SurfOfRevolution {
        self
    }

    fn convert_domain_from_nurbs_to_step(
        &self,
        k: &Kernel,
        nurb_domain: &Extent2d,
    ) -> Result<Extent2d> {
        Self::convert_domain_from_nurbs_to_step_itself(self, k, nurb_domain)
    }
}

/// Methods of [`SurfOfRevolution`] that need more than its own crate has.
pub trait SurfOfRevolutionInGeometry9Part3: Sized {
    fn reparameterize(&mut self, k: &Kernel, trim_domain: &Extent2d) -> Result<()>;
    fn reparameterize_using(
        &mut self,
        k: &Kernel,
        trim_domain: &Extent2d,
        iso: SweepIsoFn<'_>,
    ) -> Result<()>;
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()>;
    fn update_analytical_domain(
        &mut self,
        k: &Kernel,
        new_nurbs_domain: &Extent2d,
    ) -> Result<()>;
    fn update_analytical_domain_from_step(
        &mut self,
        k: &Kernel,
        new_nurbs_domain: &Extent2d,
        min_anal_uv: Point2,
        max_anal_uv: Point2,
    ) -> Result<()>;
    fn straight_generator_trim_degenerates(
        &self,
        k: &Kernel,
        step: &Extent1d,
        nurb: &Extent1d,
    ) -> Result<bool>;
    fn convert_uv_from_step_to_nurbs(&self, k: &Kernel, step_uv: Point2) -> Result<Point2>;
    fn convert_domain_from_nurbs_to_step_itself(
        &self,
        k: &Kernel,
        nurb_domain: &Extent2d,
    ) -> Result<Extent2d>;
    fn intersect_with_cone<R: Revolved>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        cone: &R,
        cone_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)>;
    fn intersect_with_sphere<R: Revolved>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        sphere: &R,
        sphere_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)>;
    fn intersect_with_surf_of_revolution<R: Revolved>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &R,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)>;
    fn intersect_with_cone_into<R: Revolved>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        cone: &R,
        cone_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        contact_tol: f64,
        out: &mut SurfaceIntersection,
    ) -> Result<bool>;
    fn intersect_with_sphere_into<R: Revolved>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        sphere: &R,
        sphere_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        contact_tol: f64,
        out: &mut SurfaceIntersection,
    ) -> Result<bool>;
    fn rebuild_step_from_nurb_parameters(&mut self, k: &Kernel) -> Result<()>;
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
    fn read_body(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
}

impl SurfOfRevolutionInGeometry9Part3 for SurfOfRevolution {
    /// Maps the NURB domain onto `trim_domain` without changing the shape
    /// (`Reparameterize`, `N_SrfReparamToInterval` in both directions), then the
    /// generator's NURB interval onto the generator direction of `trim_domain` and
    /// rebuilds the polar converter (both statuses ignored). The NURB is made first
    /// when missing (status ignored).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without NURB; `InvalidInput` where NLib would write outside
    /// its knot arrays (upstream ignores its status).
    fn reparameterize(&mut self, k: &Kernel, trim_domain: &Extent2d) -> Result<()> {
        self.reparameterize_using(k, trim_domain, &Self::own_sweep_iso)
    }

    /// [`Self::reparameterize`] with the polar converter rebuilt from the sweep iso
    /// curves of `iso` (upstream's virtual `CreateIsoParametricCurve`: a derived class
    /// such as `SmCone` passes its override).
    ///
    /// # Errors
    ///
    /// Those of [`Self::reparameterize`].
    fn reparameterize_using(
        &mut self,
        k: &Kernel,
        trim_domain: &Extent2d,
        iso: SweepIsoFn<'_>,
    ) -> Result<()> {
        // new NURB locals
        let r = Rectangle::new(
            trim_domain.min().x,
            trim_domain.max().x,
            trim_domain.min().y,
            trim_domain.max().y,
        );

        // GetOrCreateGwNurbPointer
        let mut made = Ok(());
        if self.base.nurb.is_none() {
            made = self.make_nurb(k);
            ignore_status(made.clone())?;
        }
        let Some(sur) = self.base.nurb.as_mut() else {
            return Err(match made {
                Err(e) => {
                    SolidError::surface_nurb_not_made(OP_REPARAM, SM_ERR_NULL_POINTER, Err(e))
                }
                Ok(()) => Failure::new(
                    OP_REPARAM,
                    SurfaceFailure::Defect {
                        why: "the NURB is missing after make_nurb returned success, which on \
                              success sets the NURB",
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error(),
            });
        };

        // set NURB Surface domain parameterization - no change in shape
        sur.reparam_to_interval(r, Direction::UV)?;

        // Rule 2: GenCurve NURBInterval == m_bSwapUV ? Surface->NURBUInterval :
        // Surface->NURBVInterval
        let gen_ivl = if self.swap_uv {
            trim_domain.u_interval()
        } else {
            trim_domain.v_interval()
        };
        if let Some(gen) = self.gen_curve.as_mut() {
            ignore_status(gen.edit_parameterization(k, &gen_ivl))?;
        }

        // Rule 5: Set PolarConverter from Nurb midPoint rotation isoParamCurve
        ignore_status(self.rebuild_polar_converter(k, iso))?;
        Ok(())
    }

    /// Scales the surface uniformly by `scale.x` about the world origin (when given),
    /// then rotates and moves it by `rotate_n_move` (`Transform`): the placement, the
    /// generator (status ignored) and the NURB; then the polar converter is rebuilt
    /// (status ignored). The identity frame with no or unit scale changes nothing.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a non-uniform scale or a scale below `SM_EFF_ZERO`;
    /// `InvalidInput` for a placement axis of zero length; `SM_ERR_NULL_POINTER`
    /// without generator (upstream dereferences it); those of the NURB transform.
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()> {
        self.transform_at_depth(k, rotate_n_move, scale, 0, &mut |_| Ok(()))
    }

    /// Sets the STEP domain from the NURB domain `new_nurbs_domain` and adjusts the
    /// generator to it (`UpdateAnalyticalDomain`, after the NURB has been trimmed):
    /// the STEP domain spans the converted corners (conversion statuses ignored), the
    /// generator's STEP interval becomes its V interval and the generator's knots are
    /// rescaled to the generator direction of `new_nurbs_domain` (status ignored).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without generator; those of the generator's
    /// `AdjustSTEPInterval`; [`SolidError::Unported`] from the corner conversions.
    fn update_analytical_domain(
        &mut self,
        k: &Kernel,
        new_nurbs_domain: &Extent2d,
    ) -> Result<()> {
        // convert given NurbUVDomain corners into STEPUVPoints (statuses ignored)
        let min_anal_uv =
            self.convert_uv_from_nurbs_to_step_or_written(k, new_nurbs_domain.min())?;
        let max_anal_uv =
            self.convert_uv_from_nurbs_to_step_or_written(k, new_nurbs_domain.max())?;
        self.update_analytical_domain_from_step(k, new_nurbs_domain, min_anal_uv, max_anal_uv)
    }

    /// The rest of [`Self::update_analytical_domain`] once the corners of
    /// `new_nurbs_domain` are converted to the STEP parameters `min_anal_uv` and
    /// `max_anal_uv` (upstream's virtual `ConvertUVFromNURBSToSTEP`: a derived class
    /// such as `SmSphere` or `SmTorus` converts with its override).
    fn update_analytical_domain_from_step(
        &mut self,
        k: &Kernel,
        new_nurbs_domain: &Extent2d,
        min_anal_uv: Point2,
        max_anal_uv: Point2,
    ) -> Result<()> {
        // Build desired new STEP UVDomain (min might not be smaller, if swapped)
        self.anal_uv_domain.init();
        self.anal_uv_domain.add_point(min_anal_uv);
        self.anal_uv_domain.add_point(max_anal_uv);

        let step = self.anal_uv_domain.v_interval();
        let gen = self
            .gen_curve
            .as_mut()
            .ok_or_else(|| SolidError::surface(OP_GEN, SurfaceFailure::SurfaceWithoutGenerator))?;

        // make sure m_pGenCurve Nurb domain matches crNewNurbsDomain (status ignored)
        let gen_ivl = if self.swap_uv {
            new_nurbs_domain.u_interval()
        } else {
            new_nurbs_domain.v_interval()
        };
        set_trimmed_generator_intervals(k, gen, &step, &gen_ivl)
    }

    /// Whether a straight generator that passed the revolution check becomes degenerate
    /// on the proposed intervals. Apply the trim's interval edits to the generator only.
    fn straight_generator_trim_degenerates(
        &self,
        k: &Kernel,
        step: &Extent1d,
        nurb: &Extent1d,
    ) -> Result<bool> {
        let Some(gen) = self.gen_curve() else {
            return Ok(false);
        };
        if !matches!(gen.kind(), CurveKind::Line(_)) {
            return Ok(false);
        }
        let mut trimmed = gen.clone_exact_bounded();
        set_trimmed_generator_intervals(k, &mut trimmed, step, nurb)?;
        // The surface's reparameterization edits the generator once more after rebuilding
        // the net. This is the same edit, with the same endpoints used by test #15.
        ignore_status(trimmed.edit_parameterization(k, nurb))?;
        let trimmed_degenerates =
            is_degenerate_curve(k, Some(&trimmed), &trimmed.natural_interval(), None)?;
        Ok(trimmed_degenerates
            && !is_degenerate_curve(k, Some(gen), &gen.natural_interval(), None)?)
    }

    /// The NURB parameters of the STEP parameters `step_uv` (degrees, generator
    /// parameter) (`ConvertUVFromSTEPToNURBS`): the sweep parameter from the polar
    /// converter (refined by point inversion on the sweep iso curve when the
    /// conversion is not exact; that status is ignored and its solution used) and the
    /// generator's parameter conversion, swapped with [`Self::swap_uv`].
    ///
    /// # Errors
    ///
    /// Those of the conversions and the STEP evaluation;
    /// [`SolidError::Unported`] without polar conversion (`SmSurface::LocalPointSolve`,
    /// unit `surface.surface_p5`).
    fn convert_uv_from_step_to_nurbs(&self, k: &Kernel, step_uv: Point2) -> Result<Point2> {
        // (init output to something in case of failure: the port returns the error)
        if !self.have_polar_conversion() {
            let nat_domain = self.base.natural_uv_domain();
            let mapped =
                self.anal_uv_domain
                    .point_map_to_domain(step_uv, &nat_domain, self.swap_uv)?;

            // Use numerical techniques to convert to NURBS coordinates.
            let nurbs_guess = mapped;
            let pnt = self.evaluate_step_point(k, step_uv)?;
            // (status ignored upstream: the solution is always used)
            let sol: Solution<()> = ignored(surface_local_point_solve(
                k,
                self,
                &nat_domain,
                SolverOperation::Minimize,
                pnt,
                nurbs_guess,
            ))?
            .map_or_else(Solution::new, |(_found, sol)| sol);
            return Ok(Point2::new(sol.start.param(0)?, sol.start.param(1)?));
        }

        // arrive here when polar conversions are possible
        let circle = self
            .polar_curve()
            .ok_or_else(|| SolidError::surface(OP_TO_NURBS, SurfaceFailure::NoPolarConverter))?;
        let (mut x, exact_conversion) = self
            .polar
            .convert_to_nurbs_parameter(k, circle, step_uv.x, 0.0)?;
        let y = self.gen()?.convert_t_from_step_to_nurbs(k, step_uv.y)?;

        // when the conversion was not exact
        if !exact_conversion {
            let srf_param = if self.swap_uv {
                SurfParamType::U
            } else {
                SurfParamType::V
            };
            let iso = IsoCurve::new(self.base.clone(), srf_param, y, true, true);
            let pnt = self.evaluate_step_point(k, step_uv)?;
            let ivl = iso.natural_interval();

            // do a local point solve (status ignored; the solution is always used)
            let (_found, sol3) = iso_point_inversion(k, &iso, &ivl, x, pnt)?;
            x = sol3.start.param(0)?;
        }

        // swap output when required
        Ok(if self.swap_uv {
            Point2::new(y, x)
        } else {
            Point2::new(x, y)
        })
    }

    /// The STEP domain spanned by the converted corners of the NURB domain
    /// `nurb_domain` (`SmSurface::ConvertDomainFromNURBSToSTEP`, the body shared with
    /// unit `surface.surface_p1`'s [`crate::surface::surface::Surface`]): the angles
    /// from the corners in order, the generator parameters sorted.
    ///
    /// # Errors
    ///
    /// Those of [`Self::convert_uv_from_nurbs_to_step`]; `InvalidInput` when the
    /// converted angles are reversed (`SetMinMax` fails).
    fn convert_domain_from_nurbs_to_step_itself(
        &self,
        k: &Kernel,
        nurb_domain: &Extent2d,
    ) -> Result<Extent2d> {
        crate::surface::surface::p1::convert_domain_from_nurbs_to_step_with(nurb_domain, |uv| {
            self.convert_uv_from_nurbs_to_step(k, uv)
        })
    }

    /// The intersection with the cone `cone` (`IntersectWithCone`): for a planar
    /// generator [`Self::intersect_with_surf_of_revolution`], else the general
    /// intersector is needed. `cone` stands for the `SmCone` argument until that type
    /// is ported.
    ///
    /// # Errors
    ///
    /// Those of [`Self::intersect_with_surf_of_revolution`].
    fn intersect_with_cone<R: Revolved>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        cone: &R,
        cone_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)> {
        if !self.planar_generator {
            return Ok((true, SurfaceIntersection::default()));
        }
        self.intersect_with_surf_of_revolution(k, uv_domain, cone, cone_uv_domain, approx_tol_3d)
    }

    /// The intersection with the sphere `sphere` (`IntersectWithSphere`): for a planar
    /// generator [`Self::intersect_with_surf_of_revolution`], else the general
    /// intersector is needed. `sphere` stands for the `SmSphere` argument until that
    /// type is ported.
    ///
    /// # Errors
    ///
    /// Those of [`Self::intersect_with_surf_of_revolution`].
    fn intersect_with_sphere<R: Revolved>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        sphere: &R,
        sphere_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)> {
        // Can not intersect things with non planar generator curves here
        if !self.planar_generator {
            return Ok((true, SurfaceIntersection::default()));
        }
        self.intersect_with_surf_of_revolution(
            k,
            uv_domain,
            sphere,
            sphere_uv_domain,
            approx_tol_3d,
        )
    }

    /// The intersection with `other` when both rotate about the same axis
    /// (`IntersectWithSurfOfRevolution`): both generators are rotated into this
    /// surface's start plane and intersected (`GlobalCurveIntersect` within the
    /// approximation tolerance, else `SM_EFF_ZERO_SQRT * (1 + bounding box size)`);
    /// each intersection point sweeps a circle (a degenerate curve when the common
    /// sweep interval is shorter than the tolerance), each coincident generator range
    /// gives the generator (degenerate sweep) or the four boundaries of the common
    /// region, over every common sweep interval (split at this surface's sweep
    /// boundaries). Returns whether the general intersector is needed: for a non-planar
    /// generator, the same surface, or axes that are not parallel (within
    /// `SM_EFF_ZERO_DEG`) or not coincident (within a hundredth of the tolerance).
    ///
    /// # Errors
    ///
    /// Those of the bounding box, the domain conversions, the generator copies, the
    /// generator intersection, the circles and evaluations.
    fn intersect_with_surf_of_revolution<R: Revolved>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &R,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)> {
        intersect_revolved(self, k, uv_domain, other, other_uv_domain, approx_tol_3d)
    }

    /// [`Self::intersect_with_cone`] into `out` (reset first). On an error `out` keeps
    /// what was appended before it, as upstream leaves its output arrays.
    fn intersect_with_cone_into<R: Revolved>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        cone: &R,
        cone_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        contact_tol: f64,
        out: &mut SurfaceIntersection,
    ) -> Result<bool> {
        if !self.planar_generator {
            *out = SurfaceIntersection::default();
            return Ok(true);
        }
        intersect_revolved_into(
            self,
            k,
            uv_domain,
            cone,
            cone_uv_domain,
            approx_tol_3d,
            contact_tol,
            out,
        )
    }

    /// [`Self::intersect_with_sphere`] into `out` (reset first). On an error `out` keeps
    /// what was appended before it, as upstream leaves its output arrays.
    fn intersect_with_sphere_into<R: Revolved>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        sphere: &R,
        sphere_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        contact_tol: f64,
        out: &mut SurfaceIntersection,
    ) -> Result<bool> {
        // Can not intersect things with non planar generator curves here
        if !self.planar_generator {
            *out = SurfaceIntersection::default();
            return Ok(true);
        }
        intersect_revolved_into(
            self,
            k,
            uv_domain,
            sphere,
            sphere_uv_domain,
            approx_tol_3d,
            contact_tol,
            out,
        )
    }

    /// Rebuilds the generator, placement, swap flag, STEP domain and polar converter
    /// from the NURB (`RebuildSTEPFromNURBParameters`): a degree 2 rational direction
    /// whose iso curves are coaxial circular arcs on parallel planes starting and
    /// ending on common planes ([`super::test_for_iso_circles`] at
    /// `1000 * ANALYTIC_TOL_SCALE * SM_EFF_ZERO * (1 + |corners|)` and
    /// `1000 * SM_EFF_ZERO_SQRT` radians; constant-v circles first) is the sweep; the
    /// iso curve at the start of the other direction becomes the generator, which must
    /// be planar and coplanar with the circles' axis.
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a degree 2 rational direction, without circular iso curves, for
    /// a degenerate, non-planar or not coplanar generator; those of the evaluations,
    /// the iso-circle tests and the iso curve.
    fn rebuild_step_from_nurb_parameters(&mut self, k: &Kernel) -> Result<()> {
        // check m_pNurb - a degree 2 rational surface in at least 1 direction
        let deg_u = self.base.degree(SurfParamType::U);
        let deg_v = self.base.degree(SurfParamType::V);
        if (deg_u != 2 && deg_v != 2) || !self.base.is_rational() {
            return Err(SolidError::surface(
                OP_REBUILD,
                SurfaceFailure::NurbNotAnalytic {
                    check: AnalyticCheck::DegreeAndRationality,
                },
            ));
        }

        // evaluate min/max domain points (statuses ignored upstream; the points are
        // read)
        let nurb_uv_domain = self.base.natural_uv_domain();
        let nurb_min_point = self.base.evaluate_point(nurb_uv_domain.min())?;
        let nurb_max_point = self.base.evaluate_point(nurb_uv_domain.max())?;

        // scaled zero value
        let tolerance_scale = 1000.0; // loose because surf is already labeled analytic
        let scaled_zero = tolerance_scale
            * ANALYTIC_TOL_SCALE
            * EFF_ZERO
            * (1.0 + nurb_min_point.max_dimension() + nurb_max_point.max_dimension());
        let ang_tol_rad = EFF_ZERO_SQRT * tolerance_scale;

        // The frame and angles of a direction whose iso curves are circles of a revolution:
        // a test that finds circles returns them, set at its first circle (it refuses a
        // family that is all degenerate), so they are carried with the answer.
        let revolution = |c: super::IsoCircles| {
            if c.found_circles && c.parallel_planes && c.coaxial_centers && c.planar_gen_curve {
                c.reference_frame.zip(c.angles)
            } else {
                None
            }
        };

        // test sequence of U direction (V Constant) isoCurves for circularity and
        // parallelism
        let mut revolution_no_swap_uv = None;
        if deg_u == 2 {
            revolution_no_swap_uv = revolution(super::test_for_iso_circles(
                k,
                &self.base,
                SurfParamType::V,
                scaled_zero,
                ang_tol_rad,
            )?);
        }

        // test sequence of V direction (U Constant) isoCurves
        let mut revolution_with_swap_uv = None;
        if revolution_no_swap_uv.is_none() && deg_v == 2 {
            revolution_with_swap_uv = revolution(super::test_for_iso_circles(
                k,
                &self.base,
                SurfParamType::U,
                scaled_zero,
                ang_tol_rad,
            )?);
        }

        // Let GenCurve = iso-curve from the 'other' parameter
        let (gen_dir, swap_uv, param, (ref_frame, angles)) =
            match (revolution_no_swap_uv, revolution_with_swap_uv) {
                // constant V isoParamCurves are circles
                (Some(found), _) => (SurfParamType::U, false, nurb_uv_domain.min().x, found),
                // constant U isoParamCurves are circles
                (None, Some(found)) => (SurfParamType::V, true, nurb_uv_domain.min().y, found),
                // no work - no sweep direction
                (None, None) => {
                    return Err(SolidError::surface(
                        OP_REBUILD,
                        SurfaceFailure::NurbNotAnalytic {
                            check: AnalyticCheck::NoCircularDirection,
                        },
                    ));
                }
            };
        let (min_ang_deg, max_ang_deg) = (angles.min(), angles.max());

        // create GenCurve isoParamCurve
        let iso_crv = self
            .base
            .create_iso_parametric_curve(k, gen_dir, param, IsoCurveOptions::default())?
            .curve;
        let interval = iso_crv.natural_interval();

        // no work - GenCurve is degenerate
        if iso_crv.is_degenerate(k, scaled_zero, None)? {
            return Err(SolidError::surface(
                OP_REBUILD,
                SurfaceFailure::NurbNotAnalytic {
                    check: AnalyticCheck::GeneratorIsoDegenerate,
                },
            ));
        }

        // verify GenCurve is planar and coplanar with refFrame ZAxis
        let iso_curve = Curve::from(iso_crv);
        let planar = iso_curve.is_planar(k, scaled_zero)?;
        let linear = iso_curve.is_linear(k, EFF_ZERO, false)?;
        let is_planar = planar.is_planar;
        let is_linear = linear.linear;
        if !is_planar {
            return Err(SolidError::surface(
                OP_REBUILD,
                SurfaceFailure::NurbNotAnalytic {
                    check: AnalyticCheck::GeneratorNotPlanar,
                },
            ));
        }

        // verify that plane containing genCurve also contains refFrame Z axis
        let plane_point = planar.point;
        let plane_normal = planar.normal;
        let origin_point_dist = (ref_frame.origin() - plane_point).dot(plane_normal).abs();
        let frame_plane_ortho = plane_normal.dot(ref_frame.z_axis()).abs();
        let frame_line_co_planar = if is_linear {
            (ref_frame.origin() - plane_point)
                .dot(ref_frame.z_axis().cross(linear.line_tangent))
                .abs()
        } else {
            1.0
        };
        // ((bLinear || dOriginPointDist < dScaledZero) && ((!bLinear && dFramePlaneOrtho
        // < dScaledZero) || (bLinear && dFrameLineCoPlanar < dScaledZero)))
        let is_co_planar = if is_linear {
            frame_line_co_planar < scaled_zero
        } else {
            origin_point_dist < scaled_zero && frame_plane_ortho < scaled_zero
        };
        if !is_co_planar {
            return Err(SolidError::surface(
                OP_REBUILD,
                SurfaceFailure::NurbNotAnalytic {
                    check: AnalyticCheck::GeneratorOffAxisPlane,
                },
            ));
        }

        // set m_pGenCurve
        self.gen_curve = Some(iso_curve);

        // set Analytic parameters (SetMinMax's status is ignored: reversed bounds leave
        // the domain)
        self.planar_generator = is_planar;
        self.position = ref_frame;
        self.swap_uv = swap_uv;
        let _ = self.anal_uv_domain.set_min_max_coords(
            min_ang_deg,
            interval.min(),
            max_ang_deg,
            interval.max(),
        );

        // Set PolarConverter from Nurb midPoint rotation isoParamCurve (status ignored)
        ignore_status(self.rebuild_polar_converter(k, &Self::own_sweep_iso))?;
        Ok(())
    }

    /// Reads a surface written by `WriteToDB` (`ReadFromDB`): the make-NURB and planar
    /// flags, the placement origin and axes, the STEP domain corners and the swap flag
    /// (one group per line in ASCII files), the generator (type header and record), the
    /// polar converter with its sweep circle, then the B-spline surface record.
    ///
    /// # Errors
    ///
    /// Those of the stream reads and of the generator, converter and B-spline readers;
    /// [`SolidError::InvalidInput`] for an unreadable ASCII value or type header
    /// (upstream: uninitialised), a generator not derived from `SmBSplineCurve` or
    /// nesting too deep.
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        db.enter_nested(OP_READ)?;
        let result = Self::read_body(k, db, version);
        db.leave_nested();
        result
    }

    /// The body of [`Self::read_from_db`].
    fn read_body(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        // init output object
        let mut surf = Self::empty();

        // file type
        let is_ascii = db.file_type() == FileType::Ascii;

        let (make_nurb_gen_curve, planar_generator, orig, x, y, anal_min, anal_max, swap_uv) =
            if is_ascii {
                let flag = |db: &mut DatabaseReader| -> Result<bool> {
                    let v = ascii(db.in_stream_mut().and_then(InputStream::extract_int))?;
                    db.go_to_next_line();
                    Ok(v != 0)
                };
                let dbl = |db: &mut DatabaseReader| -> Result<f64> {
                    ascii(db.in_stream_mut().and_then(InputStream::extract_double))
                };
                let vec = |db: &mut DatabaseReader| -> Result<Vec3> {
                    let a = dbl(db)?;
                    let b = dbl(db)?;
                    let c = dbl(db)?;
                    db.go_to_next_line();
                    Ok(Vec3::new(a, b, c))
                };
                let make_nurb_gen_curve = flag(db)?;
                let planar_generator = flag(db)?;
                let orig = vec(db)?;
                let x = vec(db)?;
                let y = vec(db)?;
                let a = dbl(db)?;
                let b = dbl(db)?;
                let c = dbl(db)?;
                let d = dbl(db)?;
                db.go_to_next_line();
                let swap_uv = flag(db)?;
                (
                    make_nurb_gen_curve,
                    planar_generator,
                    orig,
                    x,
                    y,
                    Point2::new(a, b),
                    Point2::new(c, d),
                    swap_uv,
                )
            } else {
                let make_nurb_gen_curve = db.read_boolean()? != 0;
                let planar_generator = db.read_boolean()? != 0;
                let orig = Vec3::new(db.read_double()?, db.read_double()?, db.read_double()?);
                let x = Vec3::new(db.read_double()?, db.read_double()?, db.read_double()?);
                let y = Vec3::new(db.read_double()?, db.read_double()?, db.read_double()?);
                let a = db.read_double()?;
                let b = db.read_double()?;
                let c = db.read_double()?;
                let d = db.read_double()?;
                let swap_uv = db.read_boolean()? != 0;
                (
                    make_nurb_gen_curve,
                    planar_generator,
                    orig,
                    x,
                    y,
                    Point2::new(a, b),
                    Point2::new(c, d),
                    swap_uv,
                )
            };

        // GenCurve
        if is_ascii {
            db.go_to_next_line();
        }
        let header = db.read_type(true)?;
        let (Some(gen_type), Some(gen_dim)) = (header.type_code, header.dim) else {
            return Err(SolidError::invalid_input(
                OP_READ,
                "generator type header not read (uninitialised upstream)",
            ));
        };
        let gen_curve = Curve::read_from_db(k, gen_type, db, gen_dim, version)?;
        // (m_pGenCurve is an SmBSplineCurve: the cast upstream)
        gen_base(&gen_curve)?;

        // PolarConverter - read directly into empty analytic
        if is_ascii {
            db.go_to_next_line();
        }
        let (polar, polar_curve) = PolarConversion::read_from_db_with_curve_object(k, db, version)?;
        surf.polar = polar;
        surf.polar_curve = polar_curve;

        // load values (the statuses of SetCanonical and SetMinMax are ignored)
        surf.gen_curve = Some(gen_curve);
        surf.make_nurb_gen_curve = make_nurb_gen_curve;
        surf.planar_generator = planar_generator;
        let _ = surf.position.set_canonical(orig, x, y);
        let _ = surf.anal_uv_domain.set_min_max(anal_min, anal_max);
        surf.swap_uv = swap_uv;

        // read the parent object
        surf.base = BSplineSurface::read_from_db(db, version)?;

        // all done
        Ok(surf)
    }
}

/// `new SmCircle(center, x, y, ivl, radius, 3)` for a radius above `SM_EFF_ZERO`, else
/// `CreateDegenerateCurve(3, center)`.
fn sweep_arc(
    k: &Kernel,
    center: Point3,
    x_axis: Vec3,
    y_axis: Vec3,
    ivl: Extent1d,
    radius: f64,
) -> Result<Curve> {
    if radius > EFF_ZERO {
        Ok(Curve::from(Ellipse::new_circle(
            k,
            center,
            x_axis,
            y_axis,
            ivl,
            radius,
            &EllipseOptions::default(),
        )?))
    } else {
        Ok(Curve::from(BSplineCurve::create_degenerate_curve(
            3, center,
        )?))
    }
}

/// [`SurfOfRevolution::intersect_with_surf_of_revolution`] of the surface of revolution
/// part of `this`, whose virtual `ConvertDomainFromNURBSToSTEP` converts this side's
/// domain (an `SmTorus` calling the inherited `IntersectWithSurfOfRevolution`).
///
/// # Errors
///
/// Those of [`SurfOfRevolution::intersect_with_surf_of_revolution`].
pub(crate) fn intersect_revolved<T: Revolved + ?Sized, R: Revolved>(
    this: &T,
    k: &Kernel,
    uv_domain: &Extent2d,
    other: &R,
    other_uv_domain: &Extent2d,
    approx_tol_3d: Option<f64>,
) -> Result<(bool, SurfaceIntersection)> {
    let mut out = SurfaceIntersection::default();
    let more = intersect_revolved_into(
        this,
        k,
        uv_domain,
        other,
        other_uv_domain,
        approx_tol_3d,
        0.0,
        &mut out,
    )?;
    Ok((more, out))
}

/// [`intersect_revolved`] into `out` (reset first). On an error `out` keeps what was appended
/// before it, as upstream leaves its output arrays.
///
/// Not upstream (#15049): `contact_tol` is the contact tolerance of the generator
/// intersection ([`revolved_contact_tol`]). Two coaxial surfaces meet in one circle per
/// meeting of their generators in a plane through the axis, so where those generators are
/// a circle and a circle or a line in its plane a hair less than tangent, by less than
/// `contact_tol`, they touch at one point and the surfaces along one circle (the contact
/// rule of `docs/booleans.md` §6). Upstream's two crossings lie `2√(2rδ)` apart across the
/// contact, wherever the rounding of the two surfaces puts them, while the surfaces stay
/// within δ of each other between them: a cut whose arc runs tangentially into its line at
/// a corner, swept round the axis of a cylinder that line sweeps onto, crossed that
/// cylinder a few hundredths of a millimetre from the corner's edge, within the tolerance
/// of both of the tool's faces there, and the imprint failed (#15049). Zero keeps
/// upstream's crossings.
pub fn intersect_revolved_into<T: Revolved + ?Sized>(
    this: &T,
    k: &Kernel,
    uv_domain: &Extent2d,
    other: &dyn Revolved,
    other_uv_domain: &Extent2d,
    approx_tol_3d: Option<f64>,
    contact_tol: f64,
    out: &mut SurfaceIntersection,
) -> Result<bool> {
    // init output
    let me = this.as_surf_of_revolution();
    *out = SurfaceIntersection::default();
    let other_rev = other.as_surf_of_revolution();

    // no work - non planar generator curves
    if !me.planar_generator || !other_rev.planar_generator {
        return Ok(true);
    }

    // no work - Self Intersection is best done by NURBS to get UV curves.
    if core::ptr::eq(core::ptr::from_ref(me), core::ptr::from_ref(other_rev)) {
        return Ok(true);
    }

    // locals
    let angular_tolerance = EFF_ZERO_DEG;
    let other_position = &other_rev.position;
    let other_origin = other_position.origin();
    let other_x_axis = other_position.x_axis();
    let other_z_axis = other_position.z_axis();
    let origin = me.position.origin();
    let x_axis = me.position.x_axis();
    let y_axis = me.position.y_axis();
    let z_axis = me.position.z_axis();

    // no work - coordinate systems are not parallel
    if !z_axis.is_parallel_to(other_z_axis, angular_tolerance) {
        return Ok(true);
    }

    // arrive here when both rotation axes are parallel to one another

    // select tolerance
    let tol = match approx_tol_3d {
        None => {
            let req = BoundingBoxRequest {
                normal: true,
                expand_by_zone_tol: true,
                ..BoundingBoxRequest::default()
            };
            let boxes = me.base.calculate_bounding_box(k, uv_domain, &req)?;
            let bbox = boxes.normal.ok_or_else(|| {
                Failure::new(
                    OP_ISECT,
                    SurfaceFailure::Defect {
                        why: "the B-spline bounding box routine, asked for the normal box, \
                              returned without it, though it returns every box it is asked for",
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error()
            })?;
            let size = bbox.size().length();
            EFF_ZERO_SQRT * (1.0 + size)
        }
        Some(t) => t,
    };

    // no work = rotation axes are not coincident
    let (distance, _) = line_point_distance(origin, z_axis, other_origin);
    if distance > tol / 100.0 {
        return Ok(true);
    }

    // map input NurbDomains to StepDomains
    let this_anal_domain = this.convert_domain_from_nurbs_to_step(k, uv_domain)?;
    let other_anal_domain = other.convert_domain_from_nurbs_to_step(k, other_uv_domain)?;

    // get input sweep domains for both surfaces in thisCurves coordinate system
    let this_sweep_ivl = this_anal_domain.u_interval();
    let other_sweep_ivl = other_anal_domain.u_interval();
    // (CCWAngleBetween's status is ignored upstream: a failed angle is 0)
    let other_x_angle_rad = ignored(z_axis.ccw_angle_between(x_axis, other_x_axis))?.unwrap_or(0.0);
    let other_x_angle_deg = other_x_angle_rad * 180.0 / PI;
    let same = z_axis.dot(other_z_axis) > 0.0; // should be +/-1.0
    let (other_start_ang_deg, other_end_ang_deg) = if same {
        (
            other_x_angle_deg + other_sweep_ivl.min(),
            other_x_angle_deg + other_sweep_ivl.max(),
        )
    } else {
        let mut s = other_x_angle_deg - other_sweep_ivl.max();
        let e = other_x_angle_deg - other_sweep_ivl.min();
        if s > e {
            s -= 360.0;
        }
        (s, e)
    };
    let other_mapped_ivl = Extent1d::from_min_max(other_start_ang_deg, other_end_ang_deg);

    // intersect the AnalDomains (split result at this sweep interval's boundaries;
    // status ignored)
    let ivls = ignored(this_sweep_ivl.intersect_periodic(&other_mapped_ivl, 360.0, true))?
        .unwrap_or_default();

    // no work - no sweep intersections
    if ivls.is_empty() {
        return Ok(false);
    }

    // get temp genCurves in the same plane
    let other_param = if same {
        -other_x_angle_deg
    } else {
        other_x_angle_deg
    };
    let this_gen = me.create_generator_from_angle(k, 0.0)?;
    let other_gen = other_rev.create_generator_from_angle(k, other_param)?;

    // intersect the genCurves together
    let this_ivl = this_gen.natural_interval();
    let other_ivl = other_gen.natural_interval();
    let opts = CurveIntersectOptions {
        skip_global_coincidence_check: false,
        handles: [Some(GenHandle(0, this_ivl)), Some(GenHandle(1, other_ivl))],
        analytic_handles: [Some(GenHandle(2, this_ivl)), Some(GenHandle(3, other_ivl))],
    };
    let solutions = this_gen.global_curve_intersect_in_contact(
        k,
        &this_ivl,
        &other_gen,
        &other_ivl,
        tol,
        &opts,
        contact_tol,
    )?;

    // (not upstream) a meeting at the seam of a closed generator comes back at both of its
    // ends (a torus touching a cylinder along its outer equator): on this generator at
    // its interval's two ends, which are one point, or on the other's at one point of this
    // one. The circle is that point's on this generator, so it is made once.
    let this_closed = this_gen.is_closed(k, &this_ivl, 0.0)?;
    let mut met: Vec<f64> = Vec::new();

    // for every genCurve/genCurve solution
    for solution in solutions.as_slice() {
        if solution.solution_type == SolutionType::SingleValue {
            let param = solution.start.param(0)?;
            let at = if this_closed && param == this_ivl.max() {
                this_ivl.min()
            } else {
                param
            };
            if met.contains(&at) {
                continue;
            }
            met.push(at);
        }

        // get Solution Start Points (statuses ignored upstream; the points are read)
        let start_point = this_gen.evaluate(k, solution.start.param(0)?, 1, true, true)?;
        let other_point = other_gen.evaluate(k, solution.start.param(1)?, 1, true, true)?;
        let sp0 = start_point.first().copied().unwrap_or(Vec3::UNDEF);
        let sp1 = start_point.get(1).copied().unwrap_or(Vec3::UNDEF);
        let op0 = other_point.first().copied().unwrap_or(Vec3::UNDEF);
        let op1 = other_point.get(1).copied().unwrap_or(Vec3::UNDEF);

        // get intersection circle CenterPoint and type
        let circle_center = origin + z_axis.dot(sp0 - origin) * z_axis;
        let circle_radius = circle_center.distance(sp0);
        let gen_curve_type = if sp1.is_parallel_to(op1, 2.0) {
            TsectCurveType::Tangent
        } else {
            TsectCurveType::Crossing
        };
        let deviation = sp0.distance(op0);

        // for every intersecting sweep interval
        for ivl in &ivls {
            let degenerate_ivl = (ivl.length() / 180.0 * PI * min2(circle_radius, 1.0)) < tol;

            // build an intersection curve for every intersection point
            if solution.solution_type == SolutionType::SingleValue {
                // the solution is either a degenerate point or a circular arc
                let (crv, curve_type) = if degenerate_ivl {
                    // get point position
                    let sweep_point = circle_center
                        + circle_radius * det::cos(ivl.min() * PI / 180.0) * x_axis
                        + circle_radius * det::sin(ivl.min() * PI / 180.0) * y_axis;

                    // A Single value solution + degenerate interval means this
                    // srf-srf XSect is a point [B661]
                    (
                        Curve::from(BSplineCurve::create_degenerate_curve(3, sweep_point)?),
                        TsectCurveType::Touching,
                    )
                } else {
                    // The SS XSect curve type matches the GenCurve XSect [B661]
                    (
                        Curve::from(Ellipse::new_circle(
                            k,
                            circle_center,
                            x_axis,
                            y_axis,
                            *ivl,
                            circle_radius,
                            &EllipseOptions::default(),
                        )?),
                        gen_curve_type,
                    )
                };

                // add curve to output
                out.curves_3d.push(crv);
                out.curve_types.push(curve_type);
                out.deviations.push(deviation);
            } else {
                // A solution raised by a coincident generator segment is either a
                // surface region (its boundaries) or a generator segment

                // get GenCurve intersection interval
                let mut gen_curve_ivl =
                    Extent1d::from_min_max(solution.start.param(0)?, solution.end.param(0)?);

                // Trim a genCurve at the interval start angle to the intersection
                // interval (may snap the interval to existing knots; status ignored)
                let mut min_angle_gen = me.create_generator_from_angle(k, ivl.min())?;
                ignore_status(min_angle_gen.trim(k, &mut gen_curve_ivl, TrimMode::Notify))?;

                if degenerate_ivl {
                    // add Trimmed GenCurve to output
                    out.curves_3d.push(min_angle_gen);
                    out.curve_types.push(TsectCurveType::Coincident);
                    out.deviations.push(0.0);
                } else {
                    // add 4 boundary curves to output

                    // Trim a genCurve at the interval end angle
                    let mut max_angle_gen = me.create_generator_from_angle(k, ivl.max())?;
                    ignore_status(max_angle_gen.trim(k, &mut gen_curve_ivl, TrimMode::Notify))?;

                    // bottom Circle
                    let bot_sweep_arc =
                        sweep_arc(k, circle_center, x_axis, y_axis, *ivl, circle_radius)?;

                    // get Top Circle Center and Radius from Solution EndPoint (status
                    // ignored upstream; the point is read)
                    let end_point = this_gen.evaluate_point(k, solution.end.param(0)?)?;
                    let top_circle_center = origin + z_axis.dot(end_point - origin) * z_axis;
                    let top_circle_radius = top_circle_center.distance(end_point);
                    let top_sweep_arc = sweep_arc(
                        k,
                        top_circle_center,
                        x_axis,
                        y_axis,
                        *ivl,
                        top_circle_radius,
                    )?;

                    // add all 4 curves to the output
                    out.curves_3d.push(min_angle_gen);
                    out.curves_3d.push(max_angle_gen);
                    out.curves_3d.push(bot_sweep_arc);
                    out.curves_3d.push(top_sweep_arc);
                    for _ in 0..4 {
                        out.curve_types.push(TsectCurveType::RegionBoundary);
                        out.deviations.push(0.0);
                    }
                }
            }
        }
    }

    for _ in 0..out.curves_3d.len() {
        out.surface1_uv_curves.push(None);
        out.surface2_uv_curves.push(None);
    }

    // all done
    Ok(false)
}
