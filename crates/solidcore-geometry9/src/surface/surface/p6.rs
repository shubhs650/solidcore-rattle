// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p6` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p6::*;
pub(crate) use ::solidcore_geometry5::surface::surface::p6::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p6::*;
pub(crate) use ::solidcore_geometry7::surface::surface::p6::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p6::*;
use crate::methods::*;

use std::sync::{Arc, Mutex, OnceLock};

use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p5::CurveMemoKey;
use crate::curve::curve::Curve;
use crate::curve::iso_curve::IsoCurve;
use crate::curve::line::Line;
use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    PreferredSolution, SolutionPairType, SolutionRequested, SolverOperation,
};
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd};
use crate::geom::solution_array::{
    Solution, SolutionArray, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::are_same;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest as CurveBoxRequest;
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;

use super::p1::CsIntersectEnfo;
use super::p2::{DerivSurfDefinition, TangencyType};
use super::p4::{global_point_solve_starts, NoObject};
use super::p5::DropPointOptions;
use super::p7::SsGlobalSolver;
use super::{Surface, SurfaceKind};
use crate::surface::surface_cache::p1::{BaseTreeMemo, PolarMemo};

// ---- SmSurface members -------------------------------------------------------------------

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part13: Sized {
    fn create_natural_uv_trim_curves(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        tgt_domain_side: SurfParamType,
        remove_degenerate_curves: bool,
    ) -> Result<NaturalUvTrimCurves>;
    #[allow(clippy::too_many_arguments)]
    fn simple_coincidence_checker_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        tol_3d: f64,
        partial_coincidence_ok: bool,
        objects: [Option<O>; 2],
        cache: Option<&crate::surface::surface_cache::SurfaceCache<O>>,
        context: &mut dyn super::p1::SurfaceSolveContext<O>,
    ) -> Result<Option<Solution<O>>>;
}

impl SurfaceInGeometry9Part13 for Surface {
    /// The trimming loop of `uv_domain` (`CreateNaturalUVTrimCurves`), counter-clockwise
    /// about the surface normal: starting at the minimum `u` side for
    /// [`SurfParamType::U`] (`(0,1) -> (0,0) -> (1,0) -> (1,1) -> (0,1)`), else at the
    /// minimum `v` side (`(0,0) -> (1,0) -> (1,1) -> (0,1) -> (0,0)`). Each side is the
    /// iso-parametric curve trimmed to the domain (orientation opposite, same, same,
    /// opposite for the minimum `u`, minimum `v`, maximum `u` and maximum `v` sides)
    /// with its UV line; with `remove_degenerate_curves` a degenerate side is dropped.
    ///
    /// # Errors
    ///
    /// Those of the iso curves and of [`Line::create_line_segment`];
    /// [`SolidError::Unported`] for kinds without a ported `CreateIsoParametricCurve`
    /// (`surface.surface_p5`).
    fn create_natural_uv_trim_curves(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        tgt_domain_side: SurfParamType,
        remove_degenerate_curves: bool,
    ) -> Result<NaturalUvTrimCurves> {
        let mut out = NaturalUvTrimCurves {
            curves_3d: Vec::new(),
            uv_curves: Vec::new(),
            orients: Vec::new(),
            max_gaps_3d: Vec::new(),
        };

        // locals
        let start_index = usize::from(tgt_domain_side != SurfParamType::U);
        let surf_domain = *uv_domain;

        for side in 0..4 {
            let current = (start_index + side) % 4;
            // side: iso direction, iso value, UV line ends, orientation
            let (param, iso, uv_start, uv_end, orient) = match current {
                // minimum U Curve [(0,0),(0,1)]
                0 => (
                    SurfParamType::U,
                    surf_domain.min().x,
                    surf_domain.evaluate(0.0, 0.0),
                    surf_domain.evaluate(0.0, 1.0),
                    OrientType::Opposite,
                ),
                // minimum V Curve [(0,0),(1,0)]
                1 => (
                    SurfParamType::V,
                    surf_domain.min().y,
                    surf_domain.evaluate(0.0, 0.0),
                    surf_domain.evaluate(1.0, 0.0),
                    OrientType::Same,
                ),
                // maximum U Curve [(1,0),(1,1)]
                2 => (
                    SurfParamType::U,
                    surf_domain.max().x,
                    surf_domain.evaluate(1.0, 0.0),
                    surf_domain.evaluate(1.0, 1.0),
                    OrientType::Same,
                ),
                // maximum V Curve [(0,1),(1,1)]
                _ => (
                    SurfParamType::V,
                    surf_domain.max().y,
                    surf_domain.evaluate(0.0, 1.0),
                    surf_domain.evaluate(1.0, 1.0),
                    OrientType::Opposite,
                ),
            };

            // create the 3D curve (approximation tolerance 0: set by the system)
            let (curve, max_gap_3d) =
                create_iso_parametric_curve(k, self, param, iso, Some(&surf_domain))?;

            // cull degenerate curves when asked
            if remove_degenerate_curves && curve.is_degenerate(k, EFF_ZERO, None)? {
                continue;
            }

            // create the UV curve
            let uv_curve =
                Line::create_line_segment(2, Vec3::from(uv_start), Vec3::from(uv_end), None)?;

            out.curves_3d.push(curve);
            out.orients.push(orient);
            out.uv_curves.push(uv_curve);
            out.max_gaps_3d.push(max_gap_3d);
        }

        Ok(out)
    }

    /// [`Surface::simple_coincidence_checker`] with lazy cache preparation for
    /// its initial global point solve. All boxing and sample tests are shared.
    ///
    /// # Errors
    /// Those of the coincidence check and prepared trimmed point classification.
    #[allow(clippy::too_many_arguments)]
    fn simple_coincidence_checker_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        tol_3d: f64,
        partial_coincidence_ok: bool,
        objects: [Option<O>; 2],
        cache: Option<&crate::surface::surface_cache::SurfaceCache<O>>,
        context: &mut dyn super::p1::SurfaceSolveContext<O>,
    ) -> Result<Option<Solution<O>>> {
        self.simple_coincidence_checker_from(
            k,
            uv_domain,
            curve,
            interval,
            tol_3d,
            partial_coincidence_ok,
            objects,
            cache,
            Some(context),
            false,
            None,
        )
    }
}

// ---- SmDerivSurfDefinition ----------------------------------------------------------------

/// Methods of [`DerivSurfDefinition`] that need more than its own crate has.
pub trait DerivSurfDefinitionInGeometry9Part2: Sized {
    fn sample_values(
        &self,
        k: &Kernel,
        surface: &Surface,
        boundary_curve: &Curve,
        boundary_interval: &Extent1d,
        options: SampleOptions,
    ) -> Result<DerivSampleValues>;
    fn sample_values_with_status(
        &self,
        k: &Kernel,
        surface: &Surface,
        boundary_curve: &Curve,
        boundary_interval: &Extent1d,
        options: SampleOptions,
    ) -> Result<(DerivSampleValues, Result<()>)>;
}

impl DerivSurfDefinitionInGeometry9Part2 for DerivSurfDefinition<'_> {
    /// The cross-derivative samples along `boundary_curve` over `boundary_interval` on
    /// `surface` (`GetSampleValues` from a surface boundary curve), for the tangency
    /// types of a surface boundary (`NoTangency`, `TanToEdges`, `MatchNeighbors`,
    /// `DirToReferenceCurve`): at `num_samples + 1` evenly spaced parameters, each
    /// curve point dropped to the surface, the cross direction chosen in the tangent
    /// plane (the binormal to the right with `off_to_the_right`, else to the left;
    /// rotated by the interpolated direction angle; or towards the tangent reference
    /// curve, mirrored per `start_at_boundary`), the surface's directional derivatives
    /// taken along it, the first derivative rescaled by the interpolated tangent
    /// length (times the reference distance) and rotated about the curve tangent by
    /// the interpolated angle. `want_2nd`/`want_3rd` also return the second/third
    /// derivatives (asking for the third evaluates three derivatives).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for another tangency type, an invalid definition, a degenerate curve
    /// tangent, a curve point that does not drop, a degenerate surface normal or
    /// tangent, a curve perpendicular to the surface, a reference curve touching the
    /// boundary or a failed UV direction; those of the evaluations;
    /// `InvalidInput` above [`MAX_BOUNDARY_SAMPLES`] intervals;
    /// [`SolidError::Unported`]: `SmSurface::DropPoint` (`surface.surface_p5`).
    fn sample_values(
        &self,
        k: &Kernel,
        surface: &Surface,
        boundary_curve: &Curve,
        boundary_interval: &Extent1d,
        options: SampleOptions,
    ) -> Result<DerivSampleValues> {
        let (values, status) =
            self.sample_values_with_status(k, surface, boundary_curve, boundary_interval, options)?;
        status?;
        Ok(values)
    }

    /// The same sampler with its native partial outputs and status kept separately.
    /// The outer error is a count-safety failure; an ordinary sample
    /// failure is the inner status. `CreateBlendSurface` ignores that status upstream.
    fn sample_values_with_status(
        &self,
        k: &Kernel,
        surface: &Surface,
        boundary_curve: &Curve,
        boundary_interval: &Extent1d,
        options: SampleOptions,
    ) -> Result<(DerivSampleValues, Result<()>)> {
        if self.num_samples > MAX_BOUNDARY_SAMPLES {
            return Err(SolidError::invalid_input(
                OP_SAMPLE,
                "too many boundary samples",
            ));
        }
        let count = usize::try_from(self.num_samples)
            .ok()
            .and_then(|n| n.checked_add(1))
            .ok_or_else(|| {
                SolidError::invalid_input(OP_SAMPLE, "boundary sample count overflow")
            })?;
        let mut out = DerivSampleValues::default();
        let mut initialized = false;
        let status = (|| {
            type T = TangencyType;
            let SampleOptions {
                off_to_the_right,
                start_at_boundary,
                want_higher: [want_2nd, want_3rd],
            } = options;
            let tt = self.tangency_type;

            // no work - Tangency types for function SmEdgeuse::CreateDerivativeSurface
            if !(tt == T::NoTangency
                || tt == T::TanToEdges
                || tt == T::MatchNeighbors
                || tt == T::DirToReferenceCurve)
            {
                return Err(SolidError::surface(
                    OP_SAMPLE,
                    SurfaceFailure::UnsupportedTangencyType,
                ));
            }

            // check state
            if !self.assert_valid(None, ObjectKey(0))? {
                return Err(SolidError::surface(
                    OP_SAMPLE,
                    SurfaceFailure::InvalidDerivativeSurface,
                ));
            }

            // the outputs grow sample by sample (upstream sizes them first)
            out = DerivSampleValues {
                second_derivs: want_2nd.then(Vec::new),
                third_derivs: want_3rd.then(Vec::new),
                ..DerivSampleValues::default()
            };
            initialized = true;

            // locals
            let mut uv_guess = Vec2::UNDEF;
            let mut reference_gap_len = 0.0;

            // get number of cross-derivatives to compute
            let num_derivatives: usize = if want_3rd {
                3
            } else if want_2nd {
                2
            } else {
                1
            };

            // for every sample point (+ 1 for the ends)
            let num_samples = self.num_samples;
            let mut ii: u64 = 0;
            while ii <= num_samples {
                let param = if ii < num_samples {
                    ii as f64 / num_samples as f64
                } else {
                    1.0
                };
                let crv_param = boundary_interval.evaluate(param);
                out.params.push(crv_param);

                // BoundaryCurve pos and tan (exact tangent values)
                let crv_pv = boundary_curve.evaluate(k, crv_param, 1, true, false)?;
                let crv_pos = vec_at(&crv_pv, 0)?;
                let mut crv_tan = vec_at(&crv_pv, 1)?;

                // insist on non-degenerate curves
                let scaled_zero = EFF_ZERO * (1.0 + boundary_interval.length());
                if crv_tan.length_squared() <= scaled_zero {
                    return Err(SolidError::surface(
                        OP_SAMPLE,
                        SurfaceFailure::ZeroLengthTangent,
                    ));
                }

                // project CurvePoint to Surface
                let guess = (ii != 0).then_some(uv_guess);
                let (success, surface_uv0) = drop_point(
                    k,
                    surface,
                    crv_pos,
                    &surface.natural_uv_domain_with_nurb(k)?,
                    guess,
                )?;
                if !success {
                    return Err(SolidError::surface(
                        OP_SAMPLE,
                        SurfaceFailure::PointDoesNotDrop,
                    ));
                }
                uv_guess = surface_uv0;

                // Surface Normal
                let mut normal = surface.evaluate_normal(k, surface_uv0, Side::Left, Side::Left)?;
                if normal.length_squared() <= EFF_ZERO {
                    return Err(SolidError::surface(OP_SAMPLE, SurfaceFailure::NoNormal));
                }
                normal = normal.unitize_or_z();

                // Surface Boundary Binormal
                let mut binormal = if off_to_the_right {
                    crv_tan.cross(normal)
                } else {
                    normal.cross(crv_tan)
                };
                let bi_length = binormal.length();
                let scaled_zero = EFF_ZERO * (1.0 + crv_tan.max_dimension());
                if bi_length <= scaled_zero {
                    return Err(SolidError::surface(
                        OP_SAMPLE,
                        SurfaceFailure::TangentAlongNormal,
                    ));
                }
                binormal /= bi_length;

                // switch on the tangency type to pick the directional derivative direction
                let surface_uv1 = match tt {
                    T::NoTangency => {
                        // 2d dir = projection of 3d binormal into surface UV space (status
                        // ignored upstream; passed on as the fork does, WR-663,
                        // tangency-labs/smlib 21dcf69)
                        surface
                            .compute_param_direction(k, surface_uv0, binormal)?
                            .unitize()?
                    }
                    T::TanToEdges | T::MatchNeighbors => {
                        // dir = linear interp between the start and end angles
                        if off_to_the_right {
                            binormal = -binormal;
                        }

                        // Project BoundaryBinormal to SurfaceUV
                        let uv_binormal = surface
                            .compute_param_direction(k, surface_uv0, binormal)
                            .map_err(|e| {
                                if e.is_unported_or_cancelled() {
                                    e
                                } else {
                                    super::p7::chained(
                                        OP_SAMPLE,
                                        SurfaceFailure::NoParameterDirection,
                                        e,
                                    )
                                }
                            })?;
                        // (status ignored upstream; passed on as the fork does)
                        let uv_binormal = uv_binormal.unitize()?;

                        // linearly interp the dir rotation angle
                        let ang_rad = deg2rad(
                            (1.0 - param) * self.start_deriv_dir_angle_deg
                                + param * self.end_deriv_dir_angle_deg,
                        );

                        // set directional derivative direction
                        uv_binormal.rotate(ang_rad)
                    }
                    T::DirToReferenceCurve => {
                        // reference point
                        let reference = self.tangent_reference.ok_or_else(|| {
                            SolidError::surface(
                                OP_SAMPLE,
                                SurfaceFailure::InputNotGiven {
                                    what: SolveInput::TangentReference,
                                },
                            )
                        })?;
                        let mut reference_pnt = reference.evaluate_point(k, crv_param)?;
                        let mut reference_gap = reference_pnt - crv_pos;
                        reference_gap_len = reference_gap.length();
                        let scaled_zero = EFF_ZERO * (1.0 + reference_pnt.max_dimension());
                        if reference_gap_len <= scaled_zero {
                            return Err(SolidError::surface(
                                OP_SAMPLE,
                                SurfaceFailure::ReferencePointOnBoundary,
                            ));
                        }

                        // Positive Dist = reference gap in same direction as 1st cross-deriv
                        let dist = reference_gap.dot(binormal);

                        if start_at_boundary {
                            // reference pnt behind the curve: mirror it about the plane
                            // perpendicular to the binormal
                            if dist < 0.0 {
                                reference_pnt += binormal * (2.0 * -dist);
                            }
                            reference_gap = reference_pnt - crv_pos;
                        } else {
                            // reference pnt in front of the curve: move in the
                            // (Mirror(RefPnt)-BoundaryCrv) direction
                            if dist > 0.0 {
                                reference_pnt += binormal * (2.0 * -dist);
                            }
                            reference_gap = crv_pos - reference_pnt;
                        }

                        // Project sGap into Surface UV plane (status ignored upstream;
                        // passed on as the fork does)
                        surface
                            .compute_param_direction(k, surface_uv0, reference_gap)?
                            .unitize()?
                    }
                    _ => {
                        return Err(SolidError::surface(
                            OP_SAMPLE,
                            SurfaceFailure::Defect {
                                why: "the tangency type has no derivative surface, but the types without one were refused on entry",
                            },
                        ))
                    }
                };

                // Surface directional derivatives up to the num of derivs being stored
                // (status ignored upstream, leaving the outputs zero; passed on as the
                // fork does, WR-663, tangency-labs/smlib 21dcf69)
                let mut tgt_values = [Vec3::new(0.0, 0.0, 0.0); 4];
                let d = surface.evaluate_directional_derivs(
                    k,
                    surface_uv0,
                    surface_uv1,
                    num_derivatives,
                    true,
                    true,
                )?;
                for (dst, src) in tgt_values.iter_mut().zip(d) {
                    *dst = src;
                }
                let [tgt0, mut tgt1, tgt2, tgt3] = tgt_values;

                // Do not support degenerate surfaces (upstream scales by 1.0 * max)
                let tgt_1st_len = tgt1.length();
                let scaled_zero = EFF_ZERO * (1.0 * tgt0.max_dimension());
                if tgt_1st_len <= scaled_zero {
                    return Err(SolidError::surface(
                        OP_SAMPLE,
                        SurfaceFailure::ZeroLengthTangent,
                    ));
                }

                // let positions = Curve Positions
                let position = crv_pos;

                // tangent length - 1. default = mag(Directional 1st-Derivativate)
                //                  2. when asked, linearly interp two given end lengths
                //                  3. when asked, scale by dist(BoundaryCurve, TangentReference)
                let mut tan_length = -1.0;
                if self.start_tan_length > 0.0 {
                    tan_length = (1.0 - param) * self.start_tan_length
                        + param * self.end_tan_scale * self.start_tan_length;
                }
                if self.tangent_reference.is_some() {
                    tan_length *= reference_gap_len;
                }

                // Change tangent length when not using the current length
                if tan_length > 0.0 {
                    tgt1 = tgt1 * tan_length / tgt_1st_len;
                }

                // When asked Rotate Tangent about BaseCurve by Ang
                let rot_angle_deg =
                    self.start_angle_deg + param * (self.end_angle_deg - self.start_angle_deg);
                let unitized = if let Ok(v) = crv_tan.unitize() {
                    crv_tan = v;
                    true
                } else {
                    crv_tan = crv_tan.unitize_or_z();
                    false
                };
                if unitized && rot_angle_deg.abs() > EFF_ZERO {
                    let mut rot = Axis2Placement::default();
                    rot.rotate_about_axis(deg2rad(rot_angle_deg), crv_tan);
                    tgt1 = rot.transform_point(tgt1);
                }

                // set outputs
                out.positions.push(position);
                out.first_derivs.push(tgt1);
                if let Some(v) = out.second_derivs.as_mut() {
                    v.push(tgt2);
                }
                if let Some(v) = out.third_derivs.as_mut() {
                    v.push(tgt3);
                }
                ii += 1;
            }

            Ok(())
        })();
        if initialized {
            // GetSampleValues calls ReSet before SetSize: even the shared blend
            // parameter buffer is zeroed, not inherited from the first sampler.
            // Each unwritten vector slot also remains zero after a sample fails.
            out.params.resize(count, 0.0);
            out.positions.resize(count, Vec3::ZERO);
            out.first_derivs.resize(count, Vec3::ZERO);
            if let Some(v) = out.second_derivs.as_mut() {
                v.resize(count, Vec3::ZERO);
            }
            if let Some(v) = out.third_derivs.as_mut() {
                v.resize(count, Vec3::ZERO);
            }
        }
        Ok((out, status))
    }
}

// ---- SmSSGlobalSolver ---------------------------------------------------------------------

impl<O: SolutionObject> SsGlobalSolver<'_, '_, O> {
    /// `SmSSGlobalSolver::IdenticalSolutions`: the base test, except that two point
    /// solutions differing only in their parameters are the same when their four
    /// surface points coincide within the 3D tolerance and both surfaces are singular
    /// at both solutions, unless both solutions lie on a seam (of either surface).
    /// When only one does, it is preferred; when neither does, the one with the
    /// smaller solution value.
    ///
    /// # Errors
    ///
    /// Those of the base test; `SM_ERR_NULL_POINTER` without surfaces;
    /// [`SolidError::Unported`]: `SmSurface::IsSingularity` (`surface.surface_p5`) for
    /// kinds without an override; those of `IsOnSeam`.
    pub fn solutions_identical(
        &self,
        k: &Kernel,
        sol1: &Solution<O>,
        sol2: &Solution<O>,
    ) -> Result<(SolutionPairType, Option<PreferredSolution>)> {
        // If the parent thinks they're identical, then they are.
        // (the solutions name the two surfaces, `this` and `&crOtherSurface`)
        let (sp_type, preferred) = if let Some(operands) = &self.operands {
            self.base.identical_solutions_in(sol1, sol2, operands)?
        } else {
            let domains = super::p1::SolveOperands {
                operands: [
                    super::p5::surface_operand(&self.base, 0, self.caches[0], self.surface1),
                    super::p5::surface_operand(&self.base, 1, self.caches[1], self.surface2),
                ],
            };
            self.base.identical_solutions_in(sol1, sol2, &domains)?
        };
        if sp_type == SolutionPairType::Identical {
            return Ok((SolutionPairType::Identical, preferred));
        }

        if sp_type == SolutionPairType::DiffParameters
            && sol1.solution_type == SolutionType::SingleValue
            && sol2.solution_type == SolutionType::SingleValue
        {
            let surf1 = self.surface1.ok_or_else(|| {
                SolidError::surface(
                    OP_SS,
                    SurfaceFailure::InputNotGiven {
                        what: SolveInput::FirstSurface,
                    },
                )
            })?;
            let surf2 = self.surface2.ok_or_else(|| {
                SolidError::surface(
                    OP_SS,
                    SurfaceFailure::InputNotGiven {
                        what: SolveInput::SecondSurface,
                    },
                )
            })?;

            // At a singularity, the same 3d point can have different uv values.
            let uv1a = Point2::new(sol1.start.param(1)?, sol1.start.param(2)?);
            let uv1b = Point2::new(sol2.start.param(1)?, sol2.start.param(2)?);
            let uv2a = Point2::new(sol1.start.param(3)?, sol1.start.param(4)?);
            let uv2b = Point2::new(sol2.start.param(3)?, sol2.start.param(4)?);

            // Check positions (points that cannot be evaluated are not shown the same, as
            // the fork, WR-663, tangency-labs/smlib 21dcf69).
            let mut pts = [Vec3::UNDEF; 4];
            for (slot, (surf, uv)) in
                pts.iter_mut()
                    .zip([(surf1, uv1a), (surf1, uv1b), (surf2, uv2a), (surf2, uv2b)])
            {
                let Some(p) = ignored(surf.evaluate_point(k, uv))? else {
                    return Ok((SolutionPairType::DiffParameters, None));
                };
                *slot = p;
            }
            let [pt1a, pt1b, pt2a, pt2b] = pts;

            let tol = self.base.tolerance_3d;

            if !pt1a.closer_than(tol, pt2a)
                || !pt1a.closer_than(tol, pt2b)
                || !pt1b.closer_than(tol, pt2a)
                || !pt1b.closer_than(tol, pt2b)
            {
                return Ok((SolutionPairType::DiffParameters, None));
            }

            // 3d points are the same.  Need to check seams and poles. If either is
            // nonsingular, they're distinct.
            let surf1_singular = is_singularity(self.kernel, surf1, uv1a, EFF_ZERO)?.0
                && is_singularity(self.kernel, surf1, uv1b, EFF_ZERO)?.0;
            let surf2_singular = is_singularity(self.kernel, surf2, uv2a, EFF_ZERO)?.0
                && is_singularity(self.kernel, surf2, uv2b, EFF_ZERO)?.0;

            // when neither Surf1 nor Surf2 solutions are on a singularity
            if !surf1_singular && !surf2_singular {
                return Ok((SolutionPairType::DiffParameters, None));
            }

            // We're at a pole.  Distinct only if they're both on a seam. When one is on
            // a seam prefer that. Else prefer the best solution.
            let k = self.kernel;
            let sol1_on_seam = is_on_seam(k, surf1, uv1a)? || is_on_seam(k, surf2, uv2a)?;
            let sol2_on_seam = is_on_seam(k, surf1, uv1b)? || is_on_seam(k, surf2, uv2b)?;

            if sol1_on_seam && !sol2_on_seam {
                return Ok((SolutionPairType::Identical, Some(PreferredSolution::First)));
            }
            if !sol1_on_seam && sol2_on_seam {
                return Ok((SolutionPairType::Identical, Some(PreferredSolution::Second)));
            }
            if !sol1_on_seam && !sol2_on_seam {
                let preferred = if sol1.start.solution_value < sol2.start.solution_value {
                    PreferredSolution::First
                } else {
                    PreferredSolution::Second
                };
                return Ok((SolutionPairType::Identical, Some(preferred)));
            }
        }

        // Identical positions, at a pole on a seam: call them distinct points.
        Ok((sp_type, None))
    }
}

// ---- sm_SCLocalSolve -----------------------------------------------------------------------

/// `sm_SCLocalSolve`: the local curve/surface solves of a curve span and a surface
/// patch for the global solvers. For minimize and maximize, first the end points of
/// the curve interval with position discontinuities (`t_conts[0] <= C0` at the start,
/// `<= DISCONTINUOUS` at the end; a point/surface solve, `sm_SpLocalSolve`) and, with
/// `process_boundary_curves`, the patch boundaries with position discontinuities (a
/// curve/curve solve against the boundary iso curve, `sm_CCLocalSolve`); then, unless
/// `skip_normalize`, curve/surface solves from three guesses (the domain middle with
/// the interval middle and ends; the first guess improved by dropping points between
/// the curve and the surface when one node's box is over three times the other's),
/// each kept when it passes the convergence test (not checked for signed directed
/// minimizes). Each solution has three variables `[t, u, v]`.
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` for an operation other than minimize, maximize, normalize
/// or signed directed minimize (an `SM_ASSERT` upstream); those of the evaluations
/// and solves, including [`SolidError::Unported`] from their missing downstream callees.
pub fn sc_local_solve<O: SolutionObject>(
    k: &Kernel,
    nodes: &ScLocalSolveNodes<'_>,
    uv_domain: &Extent2d,
    u_conts: [ContinuityType; 2],
    v_conts: [ContinuityType; 2],
    curve: &Curve,
    interval: &Extent1d,
    t_conts: [ContinuityType; 2],
    tol_3d: f64,
    opt_vectors: &[Vec3],
    op: SolverOperation,
    skip_normalize: bool,
    process_boundary_curves: bool,
) -> Result<SolutionArray<O>> {
    use SolverOperation as S;

    // check input
    if !(op == S::Minimize
        || op == S::Maximize
        || op == S::Signed3dDirectedMinimize
        || op == S::Normalize)
    {
        return Err(SolidError::invalid_input(
            OP_SC,
            "operation must be minimize, maximize, normalize or signed directed minimize",
        ));
    }

    let mut solutions = SolutionArray::new();
    let bss = nodes.patch_surface;
    let srf_eval = nodes.eval_surface;
    let c0 = code(ContinuityType::C0);
    let discontinuous = ContinuityType::Discontinuous;
    let set = |s: &mut Solution<O>, i: usize, v: f64| -> Result<()> {
        *s.start.param_mut(i)? = v;
        Ok(())
    };

    // for two passes
    for j in 0..2 {
        // Handle curve discontinuities only for min and max
        if op != S::Maximize && op != S::Minimize {
            continue;
        }

        let t_cont = cont_at(t_conts, j)?;
        if code(t_cont) <= c0 {
            // following line prevents multiple solves for points inside curve.
            if j == 1 && t_cont != discontinuous {
                continue;
            }

            let t = if j == 0 {
                interval.min()
            } else {
                interval.max()
            };

            let pnt = curve.evaluate_point(k, t)?;
            let point_sols = sp_local_solve::<O>(
                k,
                nodes,
                uv_domain,
                u_conts,
                v_conts,
                pnt,
                tol_3d,
                op,
                process_boundary_curves,
            )?;

            for sol in point_sols.as_slice() {
                let mut sol = *sol;
                sol.num_variables = 3;
                let s1 = sol.start.param(1)?;
                let s0 = sol.start.param(0)?;
                set(&mut sol, 2, s1)?;
                set(&mut sol, 1, s0)?;
                set(&mut sol, 0, t)?;
                sol.solution_type = SolutionType::SingleValue;
                solutions.add(&sol);
            }
        }

        // Handle surface boundary discontinuities (boundaries coincident with the
        // curve are taken care of by the point on surface testing above).
        if !process_boundary_curves {
            continue;
        }

        let u_cont = cont_at(u_conts, j)?;
        if code(u_cont) <= c0 {
            // Solve for internal curves only once.
            if j == 1 && u_cont != discontinuous {
                continue;
            }

            let (u, from_left) = if j == 1 {
                (uv_domain.max().x, false)
            } else {
                (uv_domain.min().x, true)
            };
            let ic = boundary_iso_curve(k, srf_eval, SurfParamType::U, u, from_left)?;

            if !ic.is_degenerate(k, EFF_ZERO, None)? {
                let v_ivl = Extent1d::from_min_max(uv_domain.min().y, uv_domain.max().y);
                // point/surface is already taken care of in above section.
                let tmp_conts = [ContinuityType::C1C2, ContinuityType::C1C2];
                let cc = super::p2::cc_local_solve::<O>(
                    k, curve, interval, tmp_conts, &ic, &v_ivl, v_conts, op, tol_3d,
                )?;
                for sol in cc.as_slice() {
                    let mut sol = *sol;
                    sol.num_variables = 3;
                    let s1 = sol.start.param(1)?;
                    set(&mut sol, 2, s1)?;
                    set(&mut sol, 1, u)?;
                    sol.solution_type = SolutionType::SingleValue;
                    solutions.add(&sol);
                }
            }
        }

        let v_cont = cont_at(v_conts, j)?;
        if code(v_cont) <= c0 {
            // Solve for internal curves only once.
            if j == 1 && v_cont != discontinuous {
                continue;
            }

            let (v, from_left) = if j == 1 {
                (uv_domain.max().y, false)
            } else {
                (uv_domain.min().y, true)
            };
            let ic = boundary_iso_curve(k, srf_eval, SurfParamType::V, v, from_left)?;

            if !ic.is_degenerate(k, EFF_ZERO, None)? {
                let u_ivl = Extent1d::from_min_max(uv_domain.min().x, uv_domain.max().x);
                // point/surface is already taken care of in above section.
                let tmp_conts = [ContinuityType::C1C2, ContinuityType::C1C2];
                let cc = super::p2::cc_local_solve::<O>(
                    k, curve, interval, tmp_conts, &ic, &u_ivl, u_conts, op, tol_3d,
                )?;
                for sol in cc.as_slice() {
                    let mut sol = *sol;
                    sol.num_variables = 3;
                    set(&mut sol, 2, v)?;
                    sol.solution_type = SolutionType::SingleValue;
                    solutions.add(&sol);
                }
            }
        }
    }

    // If we don't need to do normalize just return here
    if skip_normalize {
        return Ok(solutions);
    }

    // Take three guesses to try to solve for intersection.
    let mid_uv = uv_domain.evaluate(0.5, 0.5);
    let mut uv_guesses = [mid_uv, mid_uv, mid_uv];
    let mut t_guesses = [
        interval.evaluate(0.5),
        interval.evaluate(0.0),
        interval.evaluate(1.0),
    ];

    if let Some(curve_box) = nodes.curve_box {
        let surf_box_size = nodes.surface_box.size().length();
        let curve_box_size = curve_box.size().length();
        let no_opts = PointSolveOptions::default();

        // better start/guess point when one bounding box is much larger than the other
        if surf_box_size > 3.0 * curve_box_size {
            // Drop point from center of curve to surface
            let curve_pnt = curve.evaluate_point(k, interval.evaluate(0.5))?;
            let (found, sol) =
                local_point_solve::<O>(k, bss, uv_domain, S::Minimize, curve_pnt, uv_guesses[0])?;

            if found {
                // Drop point back to curve & replace the first guesses
                uv_guesses[0] = Point2::new(sol.start.param(0)?, sol.start.param(1)?);
                let surf_pnt = bss.evaluate_point(k, uv_guesses[0])?;

                let (found, sol) = curve.local_point_solve::<O>(
                    k,
                    interval,
                    S::Minimize,
                    surf_pnt,
                    &no_opts,
                    t_guesses[0],
                )?;

                if found {
                    t_guesses[0] = sol.start.param(0)?;
                }
            }
        }

        if curve_box_size > 3.0 * surf_box_size {
            // Drop point from center of surface to curve
            let surf_pnt = bss.evaluate_point(k, uv_domain.evaluate(0.5, 0.5))?;
            let (found, sol) = curve.local_point_solve::<O>(
                k,
                interval,
                S::Minimize,
                surf_pnt,
                &no_opts,
                t_guesses[0],
            )?;

            if found {
                // Drop point back to surface
                t_guesses[0] = sol.start.param(0)?;
                let curve_pnt = curve.evaluate_point(k, t_guesses[0])?;
                let (found, sol) = local_point_solve::<O>(
                    k,
                    bss,
                    uv_domain,
                    S::Minimize,
                    curve_pnt,
                    uv_guesses[0],
                )?;
                if found {
                    uv_guesses[0] = Point2::new(sol.start.param(0)?, sol.start.param(1)?);
                }
            }
        }
    }

    for (uv_guess, t_guess) in uv_guesses.into_iter().zip(t_guesses) {
        let found = srf_eval.local_curve_solve(
            k,
            uv_domain,
            curve,
            interval,
            op,
            tol_3d,
            opt_vectors,
            uv_guess,
            t_guess,
        )?;

        let Some(found) = found else {
            continue;
        };
        if op != S::Signed3dDirectedMinimize
            && !super::p7::pass_sc_convergence_test(k, srf_eval, found.uv, curve, found.t)?
        {
            continue;
        }

        let mut sol = Solution::new();
        sol.solution_type = SolutionType::SingleValue;
        sol.start.solution_value = found.distance;
        set(&mut sol, 0, found.t)?;
        set(&mut sol, 1, found.uv.x)?;
        set(&mut sol, 2, found.uv.y)?;
        sol.num_variables = 3;
        solutions.add(&sol);
    }

    Ok(solutions)
}

/// `SmIsoCurve(*pSrfEval, dir, value, bFromLeft)` (input clamped) as a curve.
pub fn boundary_iso_curve(
    k: &Kernel,
    surface: &Surface,
    dir: SurfParamType,
    value: f64,
    from_left: bool,
) -> Result<Curve> {
    Ok(Curve::from(IsoCurve::from_surface(
        k,
        surface.clone_for_evaluation()?,
        dir,
        value,
        from_left,
        true,
    )?))
}

/// `IsOnSeam(uv)` (virtual, default arguments): the plane override (a plane has no
/// seam), else the base body.
fn is_on_seam(k: &Kernel, surface: &Surface, uv: Point2) -> Result<bool> {
    match surface.kind() {
        SurfaceKind::Plane(p) => Ok(p.is_on_seam().0),

        SurfaceKind::Cone(_)
        | SurfaceKind::Sphere(_)
        | SurfaceKind::Torus(_)
        | SurfaceKind::BSpline(_)
        | SurfaceKind::ProceduralBlend(_)
        | SurfaceKind::BallPatch(_)
        | SurfaceKind::CurveBounded(_)
        | SurfaceKind::SrfInVolume(_)
        | SurfaceKind::SurfOfRevolution(_)
        | SurfaceKind::SurfOfExtrusion(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_) => Ok(surface.is_on_seam(k, uv, None)?.on_seam),
    }
}

/// `DropPoint(pt, domain, guess, bSuccess, uv, gap, bIsMulti)` (default
/// `SM_SO_MINIMIZE`): success and the UV point.
fn drop_point(
    k: &Kernel,
    surface: &Surface,
    pt: Point3,
    domain: &Extent2d,
    guess: Option<Point2>,
) -> Result<(bool, Point2)> {
    let opts = DropPointOptions {
        guess_uv: guess,
        ..Default::default()
    };
    let d = surface.drop_point::<NoObject>(k, pt, domain, &opts)?;
    Ok((d.success, d.result_uv))
}

/// `sm_SpLocalSolve(pSurfaceNode, pBezPatch, domain, uConts, vConts, pnt, tol, op,
/// TRUE, bProcessBoundaryCurves, sols)`.
fn sp_local_solve<O: SolutionObject>(
    k: &Kernel,
    nodes: &ScLocalSolveNodes<'_>,
    domain: &Extent2d,
    u_conts: [ContinuityType; 2],
    v_conts: [ContinuityType; 2],
    pnt: Point3,
    tol: f64,
    op: SolverOperation,
    process_boundary_curves: bool,
) -> Result<SolutionArray<O>> {
    crate::surface::surface::p5::sp_local_solve::<O>(
        k,
        nodes.eval_surface,
        domain,
        u_conts,
        v_conts,
        pnt,
        tol,
        op,
        true,
        process_boundary_curves,
    )
}
