// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_geometry7::intersect::curve_class::p1::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::curve::p3::{local_curve_intersect, PointSolveOptions};
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::labels::CURVE_CLASSIFICATION_TYPE;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{
    ang_tol_rad, eff_zero, eff_zero_param, xsect_tol3d, xsect_tol_3d_from_zones, zone_tol3d,
    zone_tol_3d, ScaledZero, SmallTopoType, UNINIT_TOL,
};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec2, Vec3, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::math::gamma;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::normal_cone::intersection_reach;
use crate::surface::surface::p1::{cache_tolerances, make_surface_cache, map_to_2d_on_curve};
use crate::surface::surface::Surface;
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled;
use crate::EntityRef;

use crate::error::intersect::IntersectFailure;

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInGeometry8<O: ClassObject + 'static>: Sized {
    fn classify_crv_loc(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        point_class: &PointClassification<O>,
        param: f64,
    ) -> Result<Point3>;
}

impl<O: ClassObject + 'static> CurveClassificationInGeometry8<O> for CurveClassification<O> {
    /// The location of a point classification with curve parameter `param`
    /// (`GetClassifyCrvLoc(const SmPointClassification*, double)`): its surf/surf/surf
    /// point when set, else the curve point.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when the curve is needed but there is none or
    /// `geometry` cannot resolve it.
    fn classify_crv_loc(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        point_class: &PointClassification<O>,
        param: f64,
    ) -> Result<Point3> {
        // When pointClassification has a stored point
        if point_class.sss_point_flag() {
            return Ok(point_class.sss_point());
        }

        // compute curve point at pointClassification parameter (status ignored)
        let curve = self.curve_geometry(geometry)?;
        Ok(ignored(curve.evaluate_point(k, param))?.unwrap_or(Vec3::UNDEF))
    }
}

/// `SmCurve::Evaluate(t, 1, TRUE, pv)` (status ignored upstream): the point and
/// tangent, undefined for a failed evaluation.
pub fn curve_evaluate_1(k: &Kernel, curve: &Curve, t: f64) -> Result<[Vec3; 2]> {
    let mut pv = [Vec3::UNDEF; 2];
    if let Some(d) = ignored(curve.evaluate(k, t, 1, true, true))? {
        for (slot, v) in pv.iter_mut().zip(d) {
            *slot = v;
        }
    }
    Ok(pv)
}

/// The gaps between a classification-curve / edge-curve intersection and its surfaces
/// (`sm_GetCCISurfaceGaps`): the first two surfaces are the curve's, the rest the
/// edge's; a surface with a UV trim curve is dropped onto locally from the trim curve
/// point at the solution parameter, the others globally.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for fewer UV curve entries than surfaces;
/// [`SolidError::Unported`] for any surface: the surface point solves (units
/// `surface.surface_p5`, `surface.surface_p4`).
pub fn get_cci_surface_gaps<S: Copy>(
    k: &Kernel,
    class_curve_point: Point3,
    edge_curve_point: Point3,
    solution: &Solution<S>,
    surfaces: &[&Surface],
    uv_curves: &[Option<&Curve>],
    edge_surface_count: usize,
) -> Result<CciSurfaceGaps> {
    // NotUsed
    let _ = edge_surface_count;
    // init output
    let mut out = CciSurfaceGaps {
        success: false,
        curve_edge_gap: class_curve_point.distance(edge_curve_point),
        curve_surface_gap: 0.0,
        edge_surface_gap: 0.0,
        uv_points: Vec::new(),
    };

    // for every surface
    for (ii, surface) in surfaces.iter().enumerate() {
        // get target Point/Surface combination
        let uv_curve = *uv_curves.get(ii).ok_or(SolidError::invalid_input(
            OP_GAPS,
            "fewer UV curves than surfaces",
        ))?;
        let point = if ii < 2 {
            class_curve_point
        } else {
            edge_curve_point
        };

        // When posible use cheap localSolve else use expensive Global Solve
        let sol: Option<(f64, Point2)> = if let Some(uv_curve) = uv_curve {
            // get UVGuessPoint
            let t_param = if ii < 2 {
                solution.start.param(0)?
            } else {
                solution.start.param(1)?
            };
            let guess = ignored(uv_curve.evaluate_point(k, t_param))?.unwrap_or(Vec3::UNDEF);
            surface_local_point_solve(k, surface, point, Point2::new(guess.x, guess.y))?
        } else {
            // get classCurvePoint/surf dist without checking trim boundaries;
            // during a Boolean operation match the deferred tree build instead of
            // building and discarding a subdivision tree before the point solve
            if k.context.doing_boolean() {
                cache_tolerances(k, surface)?;
            } else {
                let _cache = make_surface_cache::<()>(k, surface, None)?;
            }
            let size = surface_approximate_size(k, surface)?;
            match surface_global_point_solve(k, surface, size, point)? {
                Some(s) => Some(s),
                None => return Ok(out),
            }
        };

        // accumulate UVPoints and distances
        let Some((gap, uv)) = sol else {
            // Point failed to drop to connected surface
            return Ok(out);
        };
        out.uv_points.push(uv);

        // save max CurvePoint/Surface and EdgePoint/Surface gaps
        if ii < 2 {
            if gap > out.curve_surface_gap {
                out.curve_surface_gap = gap;
            }
        } else if gap > out.edge_surface_gap {
            out.edge_surface_gap = gap;
        }
    }

    // all done
    out.success = true;
    Ok(out)
}

/// The angle in `[0, PI/2]` between the tangents of two curves at their parameters
/// (`sm_GetCurveCurveAngle`); `0` without either curve or when either tangent is
/// shorter than the scaled zero of the first point. `deviation` is only used by debug
/// code upstream.
///
/// # Errors
///
/// [`SolidError::Unported`] from the evaluations.
pub fn get_curve_curve_angle(
    k: &Kernel,
    this_curve: Option<&Curve>,
    this_param: f64,
    other_curve: Option<&Curve>,
    other_param: f64,
    deviation: f64,
) -> Result<f64> {
    let _ = deviation;
    // no work - no curves
    let (Some(this_curve), Some(other_curve)) = (this_curve, other_curve) else {
        return Ok(0.0);
    };

    // Evaluate the Curve locations
    let this_pv = curve_evaluate_1(k, this_curve, this_param)?;
    let other_pv = curve_evaluate_1(k, other_curve, other_param)?;

    // check for zero-length tangents.
    let scaled_zero = this_pv[0].scaled_zero();
    if this_pv[1].length() < scaled_zero {
        return Ok(0.0);
    }
    if other_pv[1].length() < scaled_zero {
        return Ok(0.0);
    }

    // get the angle between the tangents
    let mut angle = this_pv[1].angle_between(other_pv[1]).unwrap_or(0.0);

    // return angle from 0 to PI/2
    if angle < 0.0 {
        angle = -angle;
    }
    if angle > PI / 2.0 {
        angle = (PI - angle).abs();
    }

    // all done
    Ok(angle)
}

/// [`compute_face_point_class`] on face `f` of the B-rep `b` (`sm_ComputeFacePointClass`):
/// the point is dropped onto the face's surface over the face's UV domain with the
/// trimmed cache's point testing off (all solutions kept), retrying with ten and then
/// a hundred times the intersection tolerance of `src_zone_tol_3d` and the face's zone
/// tolerance; the closest solution's UV point is classified by `SmFace::PointClassify`
/// (`bDoXSects = TRUE`, `bUseUV = TRUE`, its status ignored as upstream).
///
/// `b` is mutable because `SmFace::PointClassify` builds the face's UV trim curves.
///
/// # Errors
///
/// `SM_ERR` when no drop finds a solution; `SM_ERR_NULL_POINTER` for a face without
/// surface or a surface whose cache cannot be built; those of the point solves;
/// [`SolidError::Unported`] from the classification.
pub fn compute_face_point_class_in(
    k: &Kernel,
    b: &mut crate::topology::Brep,
    f: crate::topology::FaceId,
    point: Point3,
    src_zone_tol_3d: f64,
    point_class: &mut PointClassification<EntityRef>,
) -> Result<()> {
    use crate::query::face::p2::{point_classify, BrepCacheFace, PointClassifyOptions};
    use crate::surface::surface::p1::{make_surface_cache, make_trim_srf_cache_with_face};
    use crate::surface::surface::p4::NoObject;
    use crate::topology::face::p2 as fp2;
    const OP: &str = "intersect::curve_class::p1::compute_face_point_class_in";

    // locals: SmSurface *pSurface = pFace->GetSurface(); NER(pSurface);
    let surface = fp2::surface(b, f)?
        .ok_or_else(|| SolidError::intersect(OP, IntersectFailure::FaceWithoutSurface))?
        .clone_for_evaluation()?;
    let uv_domain = fp2::uv_domain(b, f)?;
    let face_zone_tol_3d = fp2::tolerance(b, f)?;

    // SmSurfaceCache *pSC = smsurf_GetSurfaceCache(pSurface) (the face's trimmed
    // surface cache, else its surface cache; NER when there is none). PointClassify
    // classifies through the trimmed one.
    let mut trim_cache = match make_trim_srf_cache_with_face(
        k,
        &surface,
        None::<EntityRef>,
        &mut BrepCacheFace { b: &mut *b, f },
    ) {
        Ok(c) => Some(c),
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        // no trimmed cache: the plain one is the fallback (the trimmed build's error is control
        // flow when it builds); when it does not, its error is the cause (rule 6), and a
        // cancellation or an unported step passes on as from the trimmed build
        Err(_) => match make_surface_cache(k, &surface, None::<EntityRef>) {
            Ok(_) => None,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(e) => {
                return Err(Failure::new(OP, IntersectFailure::SurfaceCacheNotBuilt)
                    .caused_by(e)
                    .into_error())
            }
        },
    };

    // Project Point to Face->Surface, point testing off (every solution is kept
    // without classifying it against the trim boundaries)
    let xsect_tol_3d = xsect_tol_3d_from_zones(k, src_zone_tol_3d, face_zone_tol_3d);
    let solve = |tol: f64| {
        surface.global_point_solve_point_test_off::<NoObject>(
            k,
            Some(NoObject),
            &uv_domain,
            SolverOperation::Intersect,
            point,
            tol,
            None,
            SolutionRequested::All,
        )
    };
    let mut solutions = solve(src_zone_tol_3d)?;

    // If global point solve fails, try again with a bigger tolerance.
    if solutions.is_empty() {
        // increased tol in hopes of a solution
        solutions = solve(10.0 * xsect_tol_3d)?;

        // If point still fails to project, give it one more try.
        if solutions.is_empty() {
            // additional increased tol in hopes of a solution
            solutions = solve(100.0 * xsect_tol_3d)?;
            // signal error and give up if point still fails to project
            if solutions.is_empty() {
                return Err(SolidError::intersect(OP, IntersectFailure::NoFoot));
            }
        }
    }

    // Find the best solution, and classify it to the face.
    let mut best_dist = crate::math::BIG_DOUBLE;
    let mut uv = Point2::new(0.0, 0.0);
    for sol in solutions.as_slice() {
        if sol.start.solution_value < best_dist {
            best_dist = sol.start.solution_value;
            let missing = || SolidError::invalid_input(OP, "point solve without parameters");
            uv = Point2::new(
                *sol.start.parameters.first().ok_or_else(missing)?,
                *sol.start.parameters.get(1).ok_or_else(missing)?,
            );
        }
    }

    // pFace->PointClassify(sUV, sSrcZoneTol3d, TRUE, TRUE, rPointClass) (status
    // ignored)
    ignored(point_classify(
        k,
        b,
        f,
        uv,
        point_class,
        PointClassifyOptions {
            src_zone_tol_3d,
            do_boundary_intersections: true,
            use_uv_classification: true,
            tgt_loops_only: false,
            tgt_loops: None,
            uv_space_okay: true,
            trim_cache: trim_cache.as_mut(),
        },
    ))?;

    // all done
    Ok(())
}

/// The tolerance within which two points of a classification curve coincide, in the
/// space the classification works in (`sm_GetXSectTol2dOr3d_ForClassifyPair`): for a
/// 3D curve the intersection tolerance of the two zone tolerances; for a UV curve on
/// `surface_1` the two tolerances mapped to UV space; for a UV curve without surface
/// `SM_EFF_ZERO_PARAM`.
///
/// # Errors
///
/// [`SolidError::Unported`] from the surface evaluation of `SmTol::MapTo2d`, and for
/// a curve of dimension other than 2 or 3 on a surface (`SmSurface::DropPoint`, unit
/// `surface.surface_p5`).
pub fn xsect_tol_2d_or_3d_for_classify_pair(
    k: &Kernel,
    src_curve: &Curve,
    surface_1: Option<&Surface>,
    src_curve_or_obj1_param: f64,
    src_curve_or_obj1_zone_tol_3d: f64,
    obj2_src_curve_param: f64,
    obj2_zone_tol_3d: f64,
) -> Result<f64> {
    // tolerance cases:
    if src_curve.dim() == 3 {
        // Curve3d
        Ok(xsect_tol_3d_from_zones(
            k,
            src_curve_or_obj1_zone_tol_3d,
            obj2_zone_tol_3d,
        ))
    } else if let Some(surface_1) = surface_1 {
        // Curve2d with m_cpSurface1
        let obj2_zone_tol_2d = zone_tol3d(
            k,
            map_to_2d_on_curve(
                k,
                obj2_zone_tol_3d,
                obj2_src_curve_param,
                src_curve,
                surface_1,
            )?,
        );
        let obj1_zone_tol_2d = zone_tol3d(
            k,
            map_to_2d_on_curve(
                k,
                src_curve_or_obj1_zone_tol_3d,
                src_curve_or_obj1_param,
                src_curve,
                surface_1,
            )?,
        );
        Ok(xsect_tol_3d_from_zones(
            k,
            obj1_zone_tol_2d,
            obj2_zone_tol_2d,
        ))
    } else {
        // Curve2d No m_cpSurface1
        Ok(xsect_tol3d(k, eff_zero_param()))
    }
}

// ---- callees in units not ported yet ---------------------------------------------------

/// `SmSurface::LocalPointSolve(domain, SM_SO_MINIMIZE, point, guess, found, sol)`:
/// the gap and UV point of the answer, if found.
fn surface_local_point_solve(
    k: &Kernel,
    surface: &Surface,
    point: Point3,
    guess: Point2,
) -> Result<Option<(f64, Point2)>> {
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    // (the status is ignored upstream, only bFoundAnswer is read)
    let Some(r) = ignored(surface.local_point_solve::<()>(
        k,
        &domain,
        SolverOperation::Minimize,
        point,
        guess,
    ))?
    else {
        return Ok(None);
    };
    if r.found {
        Ok(Some((
            r.solution.start.solution_value,
            Point2::new(r.solution.start.param(0)?, r.solution.start.param(1)?),
        )))
    } else {
        Ok(None)
    }
}

/// `SmSurface::ApproximateSize`: upstream ignores the status, leaving the size zero.
fn surface_approximate_size(k: &Kernel, surface: &Surface) -> Result<Vec2> {
    match surface.approximate_size(k, None) {
        Ok(size) => Ok(size),
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }),
        ) => Err(e),
        Err(_) => Ok(Vec2::ZERO),
    }
}

/// `SmSurface::GlobalPointSolve(domain, SM_SO_MINIMIZE, point, 0.001 * |size|, &maxDrop,
/// SM_SR_SINGLE, sols)` over the natural domain (`maxDrop` is `1.0`): the gap and UV
/// point of the first solution, if any. The status is ignored (`SmCurveClass.cpp:1045`
/// checks only the solution count), so a failed solve is an empty result. Upstream
/// switches the surface cache's point test off for the solve (`m_bPointTestEnabled`,
/// `:1040`), so its solutions are not classified against a face's trim boundaries
/// ([`Surface::global_point_solve_point_test_off`]).
fn surface_global_point_solve(
    k: &Kernel,
    surface: &Surface,
    size: Vec2,
    point: Point3,
) -> Result<Option<(f64, Point2)>> {
    let tol = 0.001 * size.length();
    let Some(bounded) = ignored(
        surface.global_point_solve_point_test_off_bounded::<crate::surface::surface::p4::NoObject>(
            k,
            Some(crate::surface::surface::p4::NoObject),
            &surface.natural_uv_domain_with_nurb(k)?,
            point,
            tol,
            1.0,
        ),
    )?
    else {
        return Ok(None);
    };
    if let Some(lower) = bounded.dropped_lower_bound {
        check_target_omission(lower, 1.0, tol)?;
    }
    Ok(bounded.solutions.as_slice().first().map(|s| {
        (
            s.start.solution_value,
            Point2::new(
                s.start.parameters.first().copied().unwrap_or(0.0),
                s.start.parameters.get(1).copied().unwrap_or(0.0),
            ),
        )
    }))
}
