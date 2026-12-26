// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface_n_lib::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::p2::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface_n_lib::p2::*;
pub(crate) use ::solidcore_geometry6::nurbs::b_spline_surface_n_lib::p2::*;
use crate::methods::*;

use crate::curve::curve::p1::{SpanAccuracy, MAX_APPROX_SPANS};
use crate::curve::curve::p2::Curve as SmCurve;
use crate::curve::curve::p2::{
    add_to_curve, flush_crv, pop_stack, push_point, stack_look, CurveEvaluate, CurveKind,
};
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p4::is_degenerate_base;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::tangent_field::{CurveEnd as TangentFieldEnd, TangentDirType, TangentField};
use crate::error::nurbs::BSplineFailure;
use crate::error::{ignored, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::certified::{next_down, next_up};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::acos;
use crate::geom::vector3d::Point3;
use crate::geom::vector3d::Vec3;
use crate::math::det;
use crate::math::{
    max2, min2, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::{
    BSplineCurve, BSplineCurveForm, BoundingBoxRequest, CanonicalData, ControlPointForm, KnotType,
};
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, SurfParamType};
use crate::nurbs::crv_basic::Boundary;
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::crv_tool::p2::KnotMap;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::index::at;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, srf_power_basis_eval_derivs, MAX_DERIVATIVE, UNIT};
use crate::nurbs::srf_adv::p1::{create_skin_spine, SkinDerivs, SkinSpineOptions, SpineAlignment};
use crate::nurbs::srf_adv::p5::{
    create_skin_srf_boundary_continuity_mapped, BoundaryContinuity, SkinBoundaryOptions,
};
use crate::nurbs::srf_basic::{Direction, Surface};
use crate::nurbs::srf_tool::p1::extract_patch;
use crate::surface::surface::Surface as SmSurface;

use super::p1::create_nlib_curve;
use super::p1::create_nlib_surface;
use super::p1::make_knots;
use super::p1::COONS_FACE_BOTTOM;
use super::p1::COONS_FACE_LEFT;
use super::p1::COONS_FACE_RIGHT;
use super::p1::COONS_FACE_TOP;
use crate::intersect::surface_drop_lib::p3::DropSolveContext;

/// `SmCurve::LocalCurveIntersect(domain, other, other_domain, tol, guess, other_guess,
/// ..)`: whether an intersection was found and its parameter on `rail` (the status is
/// ignored upstream: a failure is no intersection; `Unported` is propagated).
fn local_curve_intersect(
    k: &crate::kernel::Kernel,
    rail: &BSplineCurve,
    domain: &Extent1d,
    other: &BSplineCurve,
    other_domain: &Extent1d,
    tol: f64,
    guess: f64,
    other_guess: f64,
) -> Result<(bool, f64)> {
    let r = ignored(crate::curve::curve::p3::local_curve_intersect(
        k,
        rail,
        domain,
        other,
        other_domain,
        tol,
        guess,
        other_guess,
    ))?;
    Ok(match r.flatten() {
        Some(i) => (true, i.my_param),
        None => (false, UNDEF_DOUBLE),
    })
}

/// Methods of [`BSplineSurface`] that need more than its own crate has.
pub trait BSplineSurfaceInGeometry9Part3: Sized {
    fn create_skinned_surface(
        k: &crate::kernel::Kernel,
        cross_sections: &[BSplineCurve],
        opts: SkinnedSurfaceOptions<'_>,
    ) -> Result<Self>;
    fn create_skinned_surface_mapped(
        k: &crate::kernel::Kernel,
        cross_sections: &[BSplineCurve],
        opts: SkinnedSurfaceOptions<'_>,
        want_maps: bool,
    ) -> Result<(Self, Option<Vec<Option<KnotMap>>>)>;
}

impl BSplineSurfaceInGeometry9Part3 for BSplineSurface {
    /// The surface skinned through `cross_sections`, optionally along one or two rails
    /// and with cross-boundary derivative surfaces at its start and end
    /// (`CreateSkinnedSurface`).
    ///
    /// With `rail1_used_as_spine_curve` the cross sections are aligned along `rail1`
    /// as spine (`N_CreateSkinSpine`); otherwise they are skinned with
    /// `N_CreateSkinSrfBoundaryContinuity`, retried without the knot vector and then
    /// without the derivative surfaces when it fails. Without derivative surfaces the
    /// degree is lowered to `cross sections - 1` when needed. Two rails are
    /// synchronized first (and changed in place).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for a spine without `rail1` or intersection parameters;
    /// `SM_ERR` for rails without intersection parameters, curves or surfaces without
    /// NURB, or when the skinning fails; `InvalidInput` for no cross sections or too
    /// few intersection parameters; [`SolidError::Unported`] when two rails change
    /// their domains (`SmCurve::LocalCurveIntersect`).
    fn create_skinned_surface(
        k: &crate::kernel::Kernel,
        cross_sections: &[BSplineCurve],
        opts: SkinnedSurfaceOptions<'_>,
    ) -> Result<Self> {
        Self::create_skinned_surface_mapped(k, cross_sections, opts, false).map(|(s, _)| s)
    }

    /// [`BSplineSurface::create_skinned_surface`], also saying, when `want_maps`, where each
    /// cross section's knots went in the surface's knots across the sections ([`KnotMap`],
    /// one per section; `None` for a section whose map a step broke, and for every section on
    /// the spine path, which this does not trace). The surface is the one made without.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineSurface::create_skinned_surface`].
    fn create_skinned_surface_mapped(
        k: &crate::kernel::Kernel,
        cross_sections: &[BSplineCurve],
        opts: SkinnedSurfaceOptions<'_>,
        want_maps: bool,
    ) -> Result<(Self, Option<Vec<Option<KnotMap>>>)> {
        const OP: &str = OP_SKIN;
        let SkinnedSurfaceOptions {
            synchronized,
            cross_section_surf_param,
            approx_tol,
            mut rail1,
            mut rail2,
            rail1_used_as_spine_curve,
            intersections_with_rails,
            deriv_surfs,
            degree,
            section_params,
            homogeneous_spacing,
        } = opts;
        let num_sections = cross_sections.len();

        // check input - when using a spine, spine curve and IntersectionsWithRails
        // should be given
        if rail1_used_as_spine_curve {
            if rail1.is_none() {
                return Err(SolidError::b_spline(OP, BSplineFailure::SpineRailMissing));
            }
            if intersections_with_rails.is_none() {
                return Err(SolidError::b_spline(
                    OP,
                    BSplineFailure::RailIntersectionsMissing,
                ));
            }
        }

        if (rail1.is_some() || rail2.is_some()) && intersections_with_rails.is_none() {
            // the same condition, with upstream's other status here
            return Err(SolidError::b_spline_with_status(
                OP,
                BSplineFailure::RailIntersectionsMissing,
                crate::error::SM_ERR,
            ));
        }
        if num_sections == 0 {
            return Err(SolidError::invalid_input(OP, "no cross sections"));
        }

        // We'll need a local non-const copy of this:
        let mut int_params: Option<Vec<f64>> = intersections_with_rails.map(<[f64]>::to_vec);

        // When given two rails - synchronize the knot vectors
        if let (Some(r1), Some(r2)) = (rail1.as_deref_mut(), rail2.as_deref_mut()) {
            // Note, this will reparameterize the curves, which will render the
            // intersection parameters invalid. We'll have to correct that.
            let domain1_before = r1.natural_interval();
            let domain2_before = r2.natural_interval();

            let mut rails = [core::mem::take(r1), core::mem::take(r2)];
            let sync = BSplineCurve::synchronize_knots_of_curves(&mut rails, EFF_ZERO * 100.0);
            let [a, b] = rails;
            *r1 = a;
            *r2 = b;
            sync?;

            // See about adjusting the intersection parameters.
            let domain1_after = r1.natural_interval();
            let domain2_after = r2.natural_interval();

            if let Some(params) = int_params.as_mut() {
                let tol = 0.001
                    * crate::curve::curve::p2::approximate_length(
                        k,
                        &*r1,
                        &domain1_after,
                        6,
                        false,
                    )?
                    .0;

                // Check rail 1.
                if (domain1_after.min() - domain1_before.min()).abs() > EFF_ZERO
                    || (domain1_after.max() - domain1_before.max()).abs() > EFF_ZERO
                {
                    for (ii, sect_crv) in cross_sections.iter().enumerate() {
                        // Map the parameter from the old domain to the new one.
                        let fraction = domain1_before
                            .inversion(at(params, ii, OP)?)
                            .parameter
                            .unwrap_or(UNDEF_DOUBLE);
                        let new_param = domain1_after.evaluate(fraction);

                        // reintersect, to be safe
                        let cross_domain = sect_crv.natural_interval();
                        let (found, t_rail) = local_curve_intersect(
                            k,
                            r1,
                            &domain1_after,
                            sect_crv,
                            &cross_domain,
                            tol,
                            new_param,
                            cross_domain.min(),
                        )?;
                        let slot = params.get_mut(ii).ok_or_else(|| {
                            SolidError::invalid_input(OP, "too few intersection parameters")
                        })?;
                        *slot = if found { t_rail } else { new_param };
                    }
                }

                // Check rail 2.
                if (domain2_after.min() - domain2_before.min()).abs() > EFF_ZERO
                    || (domain2_after.max() - domain2_before.max()).abs() > EFF_ZERO
                {
                    for (ii, sect_crv) in cross_sections.iter().enumerate() {
                        // Map the parameter from the old domain to the new one.
                        let fraction = domain2_before
                            .inversion(at(params, num_sections + ii, OP)?)
                            .parameter
                            .unwrap_or(UNDEF_DOUBLE);
                        let new_param = domain2_after.evaluate(fraction);

                        let cross_domain = sect_crv.natural_interval();
                        let (found, t_rail) = local_curve_intersect(
                            k,
                            r2,
                            &domain2_after,
                            sect_crv,
                            &cross_domain,
                            tol,
                            new_param,
                            cross_domain.max(),
                        )?;
                        let slot = params.get_mut(num_sections + ii).ok_or_else(|| {
                            SolidError::invalid_input(OP, "too few intersection parameters")
                        })?;
                        *slot = if found { t_rail } else { new_param };
                    }
                }
            }
        } // end synchronizing knot vectors, if given both rails

        // load rails into rails array and save knot vector
        let mut rails: [Option<Curve>; 2] = [None, None];
        let mut knots: Vec<f64> = Vec::new();
        if let Some(r2) = rail2.as_deref() {
            knots = unique_knots(r2);
            rails[1] = Some(create_nlib_curve(r2)?);
        }
        if let Some(r1) = rail1.as_deref() {
            knots = unique_knots(r1);
            rails[0] = Some(create_nlib_curve(r1)?);
        }

        // If there are only a couple of profile curves, the degree of the rails must be
        // high enough to fit the constraints, in the sweep direction.  [B542]
        if num_sections <= 3 {
            let mut num_deriv_surfs = 0;
            if let Some(ds) = &deriv_surfs {
                num_deriv_surfs = ds.iter().filter(|d| d.is_some()).count();
            }
            let num_constraints = num_sections + num_deriv_surfs;
            for rail in rails.iter_mut().flatten() {
                let deg = rail.degree();
                if deg + 1 < num_constraints {
                    let increment = num_constraints - 1 - deg;
                    // status ignored upstream
                    if let Ok(elevated) = rail.elevate_degree(increment) {
                        *rail = elevated;
                    }
                }
            }
        }

        // iter every crossSection curve building the cross sections array
        let mut curves: Vec<Curve> = cross_sections
            .iter()
            .map(create_nlib_curve)
            .collect::<Result<_>>()?;
        // (the maps: each section's knots as given to the skinning, to themselves)
        let mut maps: Option<Vec<Option<KnotMap>>> = want_maps.then(|| {
            curves
                .iter()
                .map(|c| Some(KnotMap::identity(c.knots())))
                .collect()
        });

        // load start and end skin surface Cross-boundary derivatives
        let mut dir_array: Option<[Option<Surface>; 2]> = None;
        if let Some(ds) = &deriv_surfs {
            let mut nl_derivs: [Option<Surface>; 2] = [None, None];
            for (slot, d) in nl_derivs.iter_mut().zip(ds) {
                if let Some(d) = d {
                    *slot = Some(create_nlib_surface(d)?);
                }
            }
            if ds.iter().any(Option::is_some) {
                dir_array = Some(nl_derivs);
            }
        }

        // NLib locals
        let num_cross_curves = num_sections;
        let nl_dir = if cross_section_surf_param == SurfParamType::U {
            Direction::U
        } else {
            Direction::V
        };
        let has_rails = rail1.is_some() || rail2.is_some();
        let mut nl_deg = degree;

        // If there are no additional constraints, then use the lowest degree that will
        // interpolate the given number of cross curves in a single span. [5/28/10]
        if dir_array.is_none() && degree >= num_cross_curves {
            nl_deg = num_cross_curves - 1;
        }

        // when pIntersectionsWithRails is given
        let mut nl_knots: Option<Vec<f64>> = None;
        if let Some(params) = &int_params {
            if !knots.is_empty() {
                // use the rail knot vector
                if let Some(r) = &rails[0] {
                    nl_knots = Some(r.knots().to_vec());
                } else if let Some(r) = &rails[1] {
                    nl_knots = Some(r.knots().to_vec());
                }
            } else if dir_array.is_some() {
                // use a regularly spaced knot vector (only used with cross-boundary
                // derivatives, below)
                let mut kv = vec![0.0; num_cross_curves + nl_deg + 1];
                make_knots(params, num_cross_curves - 1, nl_deg, &mut kv)?;
                nl_knots = Some(kv);
            }
        }

        // when cross-derivatives are not specified - don't specify a knot vector
        if dir_array.is_none() {
            nl_knots = None;
        }

        let nl_surf = if rail1_used_as_spine_curve {
            // sub = Subdivision level
            let sub = if num_cross_curves < 9 { 5 } else { 2 };

            // evaluate rail curve start and use the tangent to build a orthonormal
            // vector set
            let (Some(r1), Some(spine), Some(params)) =
                (rail1.as_deref(), rails[0].as_ref(), int_params.as_deref())
            else {
                return Err(SolidError::b_spline_with_status(
                    OP,
                    BSplineFailure::Defect {
                        why: "the spine path lost the spine rail or the rail intersections, \
                              which the input check requires with a spine and nothing since \
                              removes",
                    },
                    SM_ERR_NULL_POINTER,
                ));
            };
            let pv = r1.evaluate(r1.natural_interval().min(), 1, true, false)?;
            let tangent = pv.get(1).copied().ok_or_else(|| {
                SolidError::b_spline(
                    OP,
                    BSplineFailure::Defect {
                        why: "the spine rail's evaluation with one derivative returned no \
                              derivative, and it returns one row per order asked",
                    },
                )
            })?;
            let [_, _, z_axis] = tangent.make_unit_ortho_vectors(None)?;
            // (the spine path makes the sections compatible its own way: not traced)
            if let Some(m) = maps.as_mut() {
                for x in m.iter_mut() {
                    *x = None;
                }
            }
            create_skin_spine(
                &mut curves,
                spine,
                params,
                &SkinSpineOptions {
                    make_compatible: !synchronized,
                    align: Some(SpineAlignment {
                        z0: z_axis,
                        subdiv: sub,
                    }),
                    derivs: if nl_deg < 2 {
                        SkinDerivs::None
                    } else {
                        SkinDerivs::Ends
                    },
                    degree: nl_deg,
                    dir: nl_dir,
                },
            )
            .map_err(SolidError::nurbs_routine(OP))?
        } else {
            // skin crossSections with optional rail curves and start/end
            // cross-derivative constraints
            let has_dir_array = dir_array.is_some();
            let mut sk = SkinBoundaryOptions {
                der: dir_array,
                cmp: synchronized,
                cnt: [BoundaryContinuity::G1, BoundaryContinuity::G1],
                bnd: [Boundary::Bottom, Boundary::Bottom],
                rail: if has_rails { Some(rails) } else { None },
                deg: nl_deg,
                es: approx_tol,
                dir: nl_dir,
                // Not upstream: without rails, the caller's section parameters (if any).
                ts: if has_rails {
                    int_params
                } else {
                    int_params.or_else(|| section_params.map(<[f64]>::to_vec))
                },
                kns: nl_knots,
                homogeneous_spacing,
            };
            match create_skin_srf_boundary_continuity_mapped(
                &mut curves,
                &mut sk,
                maps.as_deref_mut(),
            ) {
                Ok(s) => s,
                Err(
                    e @ (SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }),
                ) => return Err(e),
                Err(_) => {
                    // If not successful try without knots.
                    sk.kns = None;
                    match create_skin_srf_boundary_continuity_mapped(
                        &mut curves,
                        &mut sk,
                        maps.as_deref_mut(),
                    ) {
                        Ok(s) => s,
                        Err(
                            e @ (SolidError::Unported { .. }
                            | SolidError::Cancelled { .. }
                            | SolidError::OutOfFuel { .. }),
                        ) => return Err(e),
                        Err(e) => {
                            // It failed with derivative fields try it without them
                            if has_dir_array {
                                sk.der = None;
                                create_skin_srf_boundary_continuity_mapped(
                                    &mut curves,
                                    &mut sk,
                                    maps.as_deref_mut(),
                                )
                                .map_err(SolidError::nurbs_routine(OP))?
                            } else {
                                // its not working - signal an error, with the fit's
                                return Err(SolidError::nurbs_routine(OP)(e));
                            }
                        }
                    }
                }
            }
        };

        // set output
        Ok((Self::from_gw_nurb(&nl_surf), maps))
    }
}
