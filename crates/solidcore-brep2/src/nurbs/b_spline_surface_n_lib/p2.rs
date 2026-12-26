// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface_n_lib::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::p2::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface_n_lib::p2::*;
pub(crate) use ::solidcore_geometry6::nurbs::b_spline_surface_n_lib::p2::*;
pub(crate) use ::solidcore_geometry9::nurbs::b_spline_surface_n_lib::p2::*;
pub(crate) use ::solidcore_geometry10::nurbs::b_spline_surface_n_lib::p2::*;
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

use super::p1::{
    create_nlib_curve, create_nlib_surface, create_non_rational_curve_with_context, make_knots,
    COONS_FACE_BOTTOM, COONS_FACE_LEFT, COONS_FACE_RIGHT, COONS_FACE_TOP,
};
use crate::intersect::surface_drop_lib::p3::DropSolveContext;

/// Methods of [`BSplineSurface`] that need more than its own crate has.
pub trait BSplineSurfaceInBrep2: Sized {
    fn create_corner_blend(
        k: &crate::kernel::Kernel,
        curves_3d: &[BSplineCurve],
        curve_orients: &[OrientType],
        uv_curves: &[Option<BSplineCurve>],
        neighbours: &[Option<BlendNeighbour<'_>>],
        approx_tol: f64,
        tangency_tol_radians: f64,
        create_bilinear_patch: bool,
    ) -> Result<Vec<Self>>;
    fn create_corner_blend_on_faces(
        k: &crate::kernel::Kernel,
        curves_3d: &[BSplineCurve],
        curve_orients: &[OrientType],
        uv_curves: &[Option<BSplineCurve>],
        neighbours: &[Option<BlendNeighbour<'_>>],
        approx_tol: f64,
        tangency_tol_radians: f64,
        create_bilinear_patch: bool,
        face_sides: u32,
    ) -> Result<Vec<Self>>;
    fn create_corner_blend_with_context<O: crate::geom::solution_array::SolutionObject>(
        k: &crate::kernel::Kernel,
        curves_3d: &[SmCurve],
        curve_orients: &[OrientType],
        uv_curves: &[Option<BSplineCurve>],
        neighbours: &[Option<BlendNeighbour<'_>>],
        approx_tol: f64,
        tangency_tol_radians: f64,
        create_bilinear_patch: bool,
        context: Option<(
            &mut dyn crate::surface::surface::p1::SurfaceSolveContext<O>,
            &[Option<O>],
        )>,
    ) -> Result<Vec<Self>>;
    #[allow(clippy::too_many_arguments)]
    fn create_corner_blend_in<O: crate::geom::solution_array::SolutionObject>(
        k: &crate::kernel::Kernel,
        curves_3d: &[Option<&BSplineCurve>],
        curve_orients: &[OrientType],
        uv_curves: &[Option<BSplineCurve>],
        neighbours: &[Option<BlendNeighbour<'_>>],
        approx_tol: f64,
        tangency_tol_radians: f64,
        create_bilinear_patch: bool,
        context: Option<(
            &mut dyn crate::surface::surface::p1::SurfaceSolveContext<O>,
            &[Option<O>],
        )>,
        face_sides: u32,
    ) -> Result<Vec<Self>>;
}

impl BSplineSurfaceInBrep2 for BSplineSurface {
    /// Blend surfaces filling the region bounded by `curves_3d` (`CreateCornerBlend`).
    ///
    /// Curve order is counterclockwise starting with the left curve (u minimum):
    /// left, bottom, right, top for four curves; `curve_orients[i]` tells whether
    /// curve `i` runs in that direction ([`OrientType::Same`]). Rational curves are
    /// first approximated within `approx_tol / 2` by non-rational ones (with their UV
    /// curves dropped onto the surfaces).
    ///
    /// With four curves the result is one Coons patch
    /// ([`BSplineSurface::create_coons_patch`]): bilinear with
    /// `create_bilinear_patch` (UV curves and surfaces are then optional), else
    /// bicubic matching the cross tangents of the `neighbours` surfaces along their
    /// `uv_curves` within `tangency_tol_radians` (one degenerate curve without surface
    /// gives a triangular patch). More curves give an n-sided patch
    /// ([`BSplineSurface::create_n_sided_patch`]) matching the neighbours' cross
    /// tangents.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for fewer than four curves, a non-degenerate curve without surface,
    /// corner gaps above `approx_tol` and the failures of the called routines;
    /// `SM_ERR_NULL_POINTER` when a G1 blend misses too many UV curves or surfaces;
    /// `InvalidInput` for input arrays shorter than `curves_3d` or missing UV curves or
    /// surfaces where upstream dereferences them; [`SolidError::Unported`] from the
    /// neighbour surfaces' evaluators.
    fn create_corner_blend(
        k: &crate::kernel::Kernel,
        curves_3d: &[BSplineCurve],
        curve_orients: &[OrientType],
        uv_curves: &[Option<BSplineCurve>],
        neighbours: &[Option<BlendNeighbour<'_>>],
        approx_tol: f64,
        tangency_tol_radians: f64,
        create_bilinear_patch: bool,
    ) -> Result<Vec<Self>> {
        Self::create_corner_blend_on_faces(
            k,
            curves_3d,
            curve_orients,
            uv_curves,
            neighbours,
            approx_tol,
            tangency_tol_radians,
            create_bilinear_patch,
            0,
        )
    }

    /// [`BSplineSurface::create_corner_blend`] with the fork's `lFaceSides` (WR-613,
    /// tangency-labs/smlib@7fd9fb0): bit `i` of `face_sides` marks `curves_3d[i]` as
    /// lying on a face of the body. A four-sided bicubic patch passes the marks on to
    /// [`BSplineSurface::create_coons_patch_on_faces`] in its left, right, bottom, top
    /// order; other patches ignore them. `0` is upstream's `CreateCornerBlend`.
    ///
    /// # Errors
    ///
    /// As [`BSplineSurface::create_corner_blend`].
    fn create_corner_blend_on_faces(
        k: &crate::kernel::Kernel,
        curves_3d: &[BSplineCurve],
        curve_orients: &[OrientType],
        uv_curves: &[Option<BSplineCurve>],
        neighbours: &[Option<BlendNeighbour<'_>>],
        approx_tol: f64,
        tangency_tol_radians: f64,
        create_bilinear_patch: bool,
        face_sides: u32,
    ) -> Result<Vec<Self>> {
        let refs: Vec<Option<&BSplineCurve>> = curves_3d.iter().map(Some).collect();
        Self::create_corner_blend_in::<crate::surface::surface::p4::NoObject>(
            k,
            &refs,
            curve_orients,
            uv_curves,
            neighbours,
            approx_tol,
            tangency_tol_radians,
            create_bilinear_patch,
            None,
            face_sides,
        )
    }

    /// [`BSplineSurface::create_corner_blend`] over general 3D [`SmCurve`]s
    /// (`const SmTArray<SmCurve *>&`, downcast per curve via `SM_CAST_PTR(SmBSplineCurve,
    /// pCurve)` in loop order) whose rational-curve drops onto the neighbour surfaces
    /// run under the caller's face context: `context` builds the surface caches and
    /// `handles[i]` names `neighbours[i]` in them.
    ///
    /// # Errors
    ///
    /// As [`BSplineSurface::create_corner_blend`], `SM_ERR_NULL_POINTER` when a reached
    /// 3D curve is not `SmBSplineCurve`-derived, and those of the context.
    fn create_corner_blend_with_context<O: crate::geom::solution_array::SolutionObject>(
        k: &crate::kernel::Kernel,
        curves_3d: &[SmCurve],
        curve_orients: &[OrientType],
        uv_curves: &[Option<BSplineCurve>],
        neighbours: &[Option<BlendNeighbour<'_>>],
        approx_tol: f64,
        tangency_tol_radians: f64,
        create_bilinear_patch: bool,
        context: Option<(
            &mut dyn crate::surface::surface::p1::SurfaceSolveContext<O>,
            &[Option<O>],
        )>,
    ) -> Result<Vec<Self>> {
        let refs: Vec<Option<&BSplineCurve>> = curves_3d
            .iter()
            .map(|c| match c.kind() {
                CurveKind::BSpline(b) => Some(b),
                CurveKind::Line(l) => Some(&l.base),
                CurveKind::Ellipse(e) => Some(e.base()),
                CurveKind::Hyperbola(h) => Some(h.base()),
                CurveKind::Parabola(p) => Some(p.base()),
                _ => None,
            })
            .collect();
        Self::create_corner_blend_in(
            k,
            &refs,
            curve_orients,
            uv_curves,
            neighbours,
            approx_tol,
            tangency_tol_radians,
            create_bilinear_patch,
            context,
            0,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn create_corner_blend_in<O: crate::geom::solution_array::SolutionObject>(
        k: &crate::kernel::Kernel,
        curves_3d: &[Option<&BSplineCurve>],
        curve_orients: &[OrientType],
        uv_curves: &[Option<BSplineCurve>],
        neighbours: &[Option<BlendNeighbour<'_>>],
        approx_tol: f64,
        tangency_tol_radians: f64,
        create_bilinear_patch: bool,
        mut context: Option<(
            &mut dyn crate::surface::surface::p1::SurfaceSolveContext<O>,
            &[Option<O>],
        )>,
        face_sides: u32,
    ) -> Result<Vec<Self>> {
        const OP: &str = OP_CORNER;

        // check state - must have 4 or more edges
        if curves_3d.len() < 4 {
            return Err(SolidError::b_spline(
                OP,
                BSplineFailure::TooFewBoundaryCurves {
                    given: curves_3d.len(),
                },
            ));
        }
        let curve_cnt = curves_3d.len();
        let surfaces: Vec<Option<&SmSurface>> =
            neighbours.iter().map(|n| n.map(|n| n.surface)).collect();
        let surfaces = surfaces.as_slice();
        if uv_curves.len() < curve_cnt || surfaces.len() < curve_cnt {
            return Err(SolidError::invalid_input(
                OP,
                "fewer UV curves or surfaces than curves",
            ));
        }

        // check state - when bCreateBilinearPatch == FALSE, UVCurves and surfaces are
        // required for every curve except when the 4th curve in a 4 sided patch is
        // degenerate
        if !create_bilinear_patch {
            let mut null_count = 0usize;

            // for every boundary curve
            for (uv, srf) in uv_curves.iter().zip(surfaces).take(curve_cnt) {
                // count the associated NULL UVTrimCurve and Surface inputs
                if uv.is_none() || srf.is_none() {
                    null_count += 1;
                }

                // Check inputs for triangle, 4 sided and NSided cases
                if ((curve_cnt == 4 && null_count > 1) || (curve_cnt > 4 && null_count > 0))
                    && (uv.is_none() || srf.is_none())
                {
                    return Err(SolidError::b_spline(
                        OP,
                        BSplineFailure::BoundaryWithoutSurface,
                    ));
                }
            }
        }

        // convert all input edges from NURBs to NUBs
        let mut boundaries: Vec<BSplineCurve> = Vec::new();
        let mut uv_crvs: Vec<Option<BSplineCurve>> = Vec::new();
        for (i, ((curve, uv), srf)) in curves_3d.iter().zip(uv_curves).zip(neighbours).enumerate() {
            // sm_CreateNonRationalCurve: SmBSplineCurve *pNurb = SM_CAST_PTR(SmBSplineCurve, pCurve); NER(pNurb);
            let curve = (*curve)
                .ok_or_else(|| SolidError::b_spline(OP, BSplineFailure::BoundaryCurveMissing))?;
            // copy NUBs and their UVTrimCurves, approx NURBs and drop them to make their
            // UVTrimCurves
            let base = srf.map(|n| n.surface);
            let ctx = match &mut context {
                Some((solver, handles)) => Some(DropSolveContext {
                    solver: &mut **solver,
                    handle: handles.get(i).copied().flatten(),
                }),
                None => None,
            };
            let (boundary, ps_curve) = create_non_rational_curve_with_context(
                k,
                curve,
                uv.as_ref(),
                base,
                approx_tol / 2.0,
                ctx,
            )?;
            boundaries.push(boundary); // cleaned up 3d boundary curves
            uv_crvs.push(ps_curve); // associated UVTrimCurves
        }

        // If we have 4 curves then we need to reverse opposite ones and make them
        // compatible
        if boundaries.len() == 4 {
            // Not upstream (WR-613): the given 3D curves, as the body's edges run along
            // them, that the face-sided patch's guard reads its seams along
            let originals: Vec<SmCurve> = if face_sides != 0 && !create_bilinear_patch {
                // (every curve is given: the boundaries above were built from them)
                curves_3d
                    .iter()
                    .flatten()
                    .copied()
                    .map(|c| SmCurve::from(c.clone()))
                    .collect()
            } else {
                Vec::new()
            };
            return corner_blend_4(
                k,
                boundaries,
                &originals,
                uv_crvs,
                curve_orients,
                surfaces,
                approx_tol,
                tangency_tol_radians,
                create_bilinear_patch,
                face_sides,
            );
        }

        corner_blend_n(
            k,
            boundaries,
            uv_crvs,
            curve_orients,
            surfaces,
            approx_tol,
            tangency_tol_radians,
        )
    }
}

/// The four-sided branch of `CreateCornerBlend`; `face_sides` is the fork's
/// `lFaceSides` (WR-613), bit `i` for curve `i`.
fn corner_blend_4(
    k: &crate::kernel::Kernel,
    mut boundaries: Vec<BSplineCurve>,
    originals: &[SmCurve],
    mut uv_crvs: Vec<Option<BSplineCurve>>,
    curve_orients: &[OrientType],
    surfaces: &[Option<&SmSurface>],
    approx_tol: f64,
    tangency_tol_radians: f64,
    create_bilinear_patch: bool,
    face_sides: u32,
) -> Result<Vec<BSplineSurface>> {
    const OP: &str = OP_CORNER;
    let oob = || SolidError::invalid_input(OP, "curve index out of range");

    // for every boundary - set orientations
    for ii in 0..4 {
        // make bot & right orientation = Same, top & left orientation = Opposite
        let orient = at(curve_orients, ii, OP)?;
        if ((ii == TOP || ii == LEFT) && orient == OrientType::Same)
            || ((ii == BOT || ii == RIGHT) && orient != OrientType::Same)
        {
            let b = boundaries.get_mut(ii).ok_or_else(oob)?;
            let ivl = b.natural_interval();
            b.reverse_parameterization(&ivl)?;
            if let Some(uv) = uv_crvs.get_mut(ii).and_then(Option::as_mut) {
                let ivl = uv.natural_interval();
                uv.reverse_parameterization(&ivl)?;
            }
        }
    }

    // make left/right curve pair compatible (union knot vectors), normalizing the
    // domains first (MakeCurvesCompatible normalizes them anyway)
    let unit_ivl = Extent1d::from_min_max(0.0, 1.0);
    // There's a hard-coded knot tolerance everywhere of 1e-8 ... use that, increased a
    // bit for safety.   [T1000C, bd, 21 Dec 05]
    let knot_tol = 2.0e-8;
    with_pair(&mut boundaries, LEFT, RIGHT, |pair| {
        for c in pair.iter_mut() {
            let _ = c.edit_parameterization(&unit_ivl);
        }
        BSplineCurve::make_curves_compatible(pair, knot_tol)
    })??;

    // make top/bot curve pair compatible (union knot vectors)
    with_pair(&mut boundaries, BOT, TOP, |pair| {
        BSplineCurve::make_curves_compatible(pair, knot_tol)
    })??;

    let mut tans: Vec<BSplineCurve> = Vec::new();

    // when working with crossTangents (making g1 patches)
    if !create_bilinear_patch {
        // make sure all UVCurves have same parameter range as 3DCurve
        for (b, uv) in boundaries.iter().zip(uv_crvs.iter_mut()) {
            if let Some(uv) = uv {
                uv.edit_parameterization(&b.natural_interval())?;
            }
        }

        // for every boundary curve - Create Tangent Fields
        let mut tan_curves: Vec<BSplineCurve> = Vec::with_capacity(4);
        for ii in 0..4 {
            let (start_idx, end_idx) = if ii % 2 == 1 {
                (LEFT, RIGHT)
            } else {
                (BOT, TOP)
            };
            let start_curve = boundaries.get(start_idx).ok_or_else(oob)?;
            let end_curve = boundaries.get(end_idx).ok_or_else(oob)?;
            let normalized = if ii >= 2 { 1.0 } else { 0.0 };
            let start_param = start_curve.natural_interval().evaluate(normalized);
            let end_param = end_curve.natural_interval().evaluate(normalized);

            let boundary_curve = boundaries.get(ii).ok_or_else(oob)?;

            let tan_curve = if let Some(srf) = at(surfaces, ii, OP)? {
                // build temporary crossTangent curve function and an approximate
                // piecewise hermite curve to it
                let uv = uv_crvs
                    .get(ii)
                    .and_then(Option::as_ref)
                    .ok_or_else(|| SolidError::invalid_input(OP, "missing UV curve"))?;
                tangent_field_curve(
                    k,
                    2.0 * approx_tol,
                    boundary_curve,
                    uv,
                    srf,
                    (start_curve, start_param),
                    (end_curve, end_param),
                    tangency_tol_radians,
                )?
            } else {
                // a degenerate curve which does not 'lie' on a surface
                if !boundary_curve.is_degenerate(k, EFF_ZERO, None)? {
                    return Err(SolidError::b_spline(
                        OP,
                        BSplineFailure::FreeBoundaryNotDegenerate,
                    ));
                }

                // get neighbor curve endPoint tangents (SmCurve::Evaluate default:
                // non-zero tangents)
                let pv1 = start_curve.evaluate(start_param, 1, true, true)?;
                let pv2 = end_curve.evaluate(end_param, 1, true, true)?;
                let t1 = at(&pv1, 1, OP)?;
                let t2 = at(&pv2, 1, OP)?;

                // Create degree 3 crossTangent Vector linear interpolation of
                // crossTangent values
                let cntrl_poly = [t1, t1, t2, t2];
                let mut tan = BSplineCurve::create_canonical(&CanonicalData {
                    dim: 3,
                    degree: 3,
                    control_points: &cntrl_poly,
                    form: BSplineCurveForm::Unspecified,
                    knot_multiplicities: &[4, 4],
                    knots: &[0.0, 1.0],
                    knot_type: KnotType::Unspecified,
                    weights: None,
                    trim: None,
                })?;
                let trim_ivl = boundary_curve.natural_interval();
                tan.edit_parameterization(&trim_ivl)?;
                tan
            };

            // add crossTangent function to ordered array
            tan_curves.push(tan_curve);
        }

        // create [left, right, bot, top] ordered crossTangent curve array
        let mut tc: Vec<Option<BSplineCurve>> = tan_curves.into_iter().map(Some).collect();
        for idx in [LEFT, RIGHT, BOT, TOP] {
            let c = tc.get_mut(idx).and_then(Option::take).ok_or_else(oob)?;
            tans.push(c);
        }
    }

    // let tol = SM_ZONE_TOL_3D * boundaryCurve->BoundingBox maxDimension
    let mut bbox = Extent3d::new();
    for b in &boundaries {
        let ivl = b.natural_interval();
        let boxes = b.calculate_bounding_box(
            &ivl,
            BoundingBoxRequest {
                normal: true,
                pseudo: false,
                polar: false,
            },
        )?;
        let cbox = boxes.normal.unwrap_or_default();
        bbox = bbox.union(&cbox);
    }
    let tol = ZONE_TOL_3D * bbox.size().max_dimension();

    // create [left, right, bot, top] ordered boundary curve array
    let mut bc: Vec<Option<BSplineCurve>> = boundaries.into_iter().map(Some).collect();
    let mut bounds: Vec<BSplineCurve> = Vec::with_capacity(4);
    for idx in [LEFT, RIGHT, BOT, TOP] {
        let c = bc.get_mut(idx).and_then(Option::take).ok_or_else(oob)?;
        bounds.push(c);
    }

    // build coons patch and save result
    // Not upstream (WR-613; tangency-labs/smlib@7fd9fb0): the face sides in bounds'
    // order (left, right, bottom, top)
    let mut coons_face_sides = 0;
    if face_sides & (1 << LEFT) != 0 {
        coons_face_sides |= COONS_FACE_LEFT;
    }
    if face_sides & (1 << RIGHT) != 0 {
        coons_face_sides |= COONS_FACE_RIGHT;
    }
    if face_sides & (1 << BOT) != 0 {
        coons_face_sides |= COONS_FACE_BOTTOM;
    }
    if face_sides & (1 << TOP) != 0 {
        coons_face_sides |= COONS_FACE_TOP;
    }
    // the face-sided patch's sides, before the mean-twist patch consumes them. Only where
    // every side has a surface: the guard proves each side's seam with that side's
    // surface, and a side without one (a triangular patch's) would be left unheld
    let surfaced = (0..4).all(|ii| matches!(surfaces.get(ii), Some(Some(_))));
    let face_sided = (coons_face_sides != 0 && !create_bilinear_patch && surfaced)
        .then(|| (bounds.clone(), tans.clone()));
    let coons = BSplineSurface::create_coons_patch_on_faces(
        tol,
        create_bilinear_patch,
        &mut bounds,
        &mut tans,
        0,
    )?;
    if create_bilinear_patch {
        return Ok(vec![coons]);
    }

    // Not upstream (WR-547; tangency-labs/smlib@cae8618): the patch tangent to its sides'
    // surfaces
    let tangent =
        make_coons_patch_tangent_to_sides(k, &coons, &uv_crvs, surfaces, tangency_tol_radians)?;

    // Not upstream (WR-613): a patch that meets its face sides exactly, where every side
    // is proved within the largest angle the patch that ships otherwise is proved to
    // reach, so the largest angle over the sides is no larger
    let bar = tangent.unwrap_or(coons);
    let Some(face_sided) = face_sided else {
        return Ok(vec![bar]);
    };
    let sides = CoonsSides {
        curves: originals,
        uv_curves: &uv_crvs,
        surfaces,
        face_sides,
    };
    // the seam check's tangent angle (`make_coons_patch_tangent_to_sides`' target)
    let target = (ANG_TOL_DEG * (PI / 180.0)).min(tangency_tol_radians);
    let patch = face_sided_or_bar(k, tol, face_sided, coons_face_sides, &sides, bar, target)?;
    Ok(vec![patch])
}

/// Not the fork's (WR-613): the face-sided corner patch ([`face_sided_patch`]) built from
/// `face_sided` (the sides and cross tangents before the mean-twist patch consumed them,
/// with `coons_face_sides` in [`BSplineSurface::create_coons_patch_on_faces`]' bits) where
/// a candidate is taken, else `bar` (the patch that ships otherwise) bit for bit.
///
/// The attempt is an addition to the shipped patch, so it never fails a corner the shipped
/// patch builds, save for work given up ([`keep_bar_on_error`]): an error anywhere in it (building the face-sided patch, refining or
/// grading a candidate, projecting its rows, reading or proving a seam) keeps `bar`, as
/// no candidate taken would ([`keep_bar_on_error`]).
///
/// # Errors
///
/// The statuses [`SolidError::is_unported_or_cancelled`] passes on (an unported call, a
/// cancellation, face trims unavailable, a spent certification budget) from the attempt.
pub fn face_sided_or_bar(
    k: &crate::kernel::Kernel,
    tol: f64,
    (mut face_bounds, mut face_tans): (Vec<BSplineCurve>, Vec<BSplineCurve>),
    coons_face_sides: u32,
    sides: &CoonsSides<'_, '_>,
    bar: BSplineSurface,
    target: f64,
) -> Result<BSplineSurface> {
    let attempt = (|| -> Result<Option<BSplineSurface>> {
        let twisted = BSplineSurface::create_coons_patch_on_faces(
            tol,
            false,
            &mut face_bounds,
            &mut face_tans,
            coons_face_sides,
        )?;
        face_sided_patch(k, &twisted, &bar, sides, target)
    })();
    Ok(keep_bar_on_error(attempt)?.unwrap_or(bar))
}

/// Not the fork's (WR-613): a corner patch that meets every face side exactly (`twisted`,
/// built with the blend side's twist at each corner between a face side and a blend side)
/// and is proved, on every side with a surface, within the largest angle `bar` is proved
/// to reach ([`seam_limit`], capped at `target`); `None` when no candidate is, and the
/// caller keeps `bar`. `bar` is the patch that ships otherwise: the mean-twist patch as
/// WR-547 leaves it.
///
/// Candidates, in order: `twisted` as built; then `twisted` refined to 8, 16, 32 and 64
/// spans each way, each with 0 to [`MAX_CORNER_GRADE`] halvings of the first span along
/// each blend side toward each face-side/blend-side corner, its side rows projected with
/// the face sides ([`project_coons_side_rows`]). The first that passes the measured screen
/// ([`read_within`]: each side's seam reading, [`coons_side_seams`], through
/// [`seam_normal_angle`], the seam check's own function, stations and metric) and the
/// proof ([`certified_within`]: on every side with a surface, its largest normal angle over
/// the whole side, not only at the stations, is proved at most the limit,
/// [`seam_angle_within`]) is taken. At most 1 + 4 x 4 candidates (the twisted patch, then
/// four refinements by four gradings): bounded work.
///
/// The rule is on the largest angle over all sides, so the error is not moved: a side of
/// the candidate may read higher than `bar`'s same side, but never above what `bar` is
/// proved to reach on its worst side.
///
/// [`seam_angle_within`]: crate::query::seam_bound::seam_angle_within
/// [`seam_normal_angle`]: crate::query::continuity::seam_normal_angle
fn face_sided_patch(
    k: &crate::kernel::Kernel,
    twisted: &BSplineSurface,
    bar: &BSplineSurface,
    sides: &CoonsSides<'_, '_>,
    target: f64,
) -> Result<Option<BSplineSurface>> {
    let CoonsSides {
        uv_curves,
        surfaces,
        face_sides,
        ..
    } = *sides;
    if twisted.is_rational() || bar.is_rational() {
        return Ok(None);
    }
    // "Certify geometry" off (`Kernel::uncertified`): the seam check's readings at its stations
    // stand for the proved lower bounds, and a candidate the readings take is not proved too
    let uncertified = k.uncertified();
    let bar_lower = if uncertified {
        let read = coons_side_seams(k, bar, sides, f64::INFINITY)?;
        read.map(|r| match r {
            SideSeam::Read(a) => a,
            SideSeam::Free => None,
        })
    } else {
        coons_side_lower_bounds(k, bar, sides)?
    };
    let surfaced = std::array::from_fn(|i| matches!(surfaces.get(i), Some(Some(_))));
    let Some(limit) = seam_limit(target, &bar_lower, surfaced) else {
        return Ok(None);
    };
    let taken = |cand: &BSplineSurface| -> Result<bool> {
        let cand_seams = coons_side_seams(k, cand, sides, limit)?;
        if !read_within(&cand_seams, limit) {
            return Ok(false);
        }
        if uncertified {
            return Ok(true);
        }
        certified_within(k, cand, &cand_seams, limit, sides, CERTIFY_PIECES)
    };
    if taken(twisted)? {
        return Ok(Some(twisted.clone()));
    }
    for spans in COONS_REFINEMENTS {
        for grade in 0..=MAX_CORNER_GRADE {
            let mut attempt = twisted.clone();
            refine_to_spans(&mut attempt, SurfParamType::U, spans)?;
            refine_to_spans(&mut attempt, SurfParamType::V, spans)?;
            grade_corner_spans(&mut attempt, face_sides, grade)?;
            project_coons_side_rows(k, &mut attempt, uv_curves, surfaces, face_sides)?;
            if taken(&attempt)? {
                return Ok(Some(attempt));
            }
        }
    }
    Ok(None)
}

/// Not the fork's (WR-613): each side's seam reading of `patch` (left, bottom, right,
/// top): [`seam_normal_angle`](crate::query::continuity::seam_normal_angle) between the
/// patch and the side's surface along the side's 3D curve as given ([`CoonsSides::curves`],
/// the curve the body's edge runs along) over its natural interval, both in their surfaces'
/// own senses (the reading folds the senses out). Along the non-rational approximation the
/// patch interpolates instead, the reading misses a rise the body's edge shows (#18640:
/// `corner3x2` read 5.92e-3 on both patches where the body's edge reads main's 3.836e-3
/// and the candidate's 3.2e-7 above it). A
/// reading that fails with an error other than an unported call or a cancellation reads
/// nothing.
///
/// A side reading past `limit` reads nothing (`None`): it is given up at its first station
/// past `limit` ([`seam_normal_angle_within`](crate::query::continuity::seam_normal_angle_within)),
/// as [`read_within`] refuses it whatever the rest would read. The sides after the first
/// whose reading [`read_within`] refuses are not read (left [`SideSeam::Free`]): the screen's
/// answer is already no, and each reading is a nearest-point solve at every station.
fn coons_side_seams(
    k: &crate::kernel::Kernel,
    patch: &BSplineSurface,
    sides: &CoonsSides<'_, '_>,
    limit: f64,
) -> Result<[SideSeam; 4]> {
    let patch = SmSurface::from(patch.clone());
    let mut out = [SideSeam::Free; 4];
    for (i, slot) in out.iter_mut().enumerate() {
        let (Some(Some(surface)), Some(curve)) = (sides.surfaces.get(i), sides.curves.get(i))
        else {
            continue;
        };
        // a reading past `limit` is refused whatever it is, so it is read only as far as the
        // first station past it (`seam_normal_angle_within`): the screen's answer is the same
        let read = crate::query::continuity::seam_normal_angle_within(
            k,
            curve,
            curve.natural_interval(),
            [(&patch, 1.0), (surface, 1.0)],
            limit,
        );
        let seam = SideSeam::Read(match read {
            Ok(angle) => angle,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => None,
        });
        *slot = seam;
        if !read_within(
            &[seam, SideSeam::Free, SideSeam::Free, SideSeam::Free],
            limit,
        ) {
            break;
        }
    }
    Ok(out)
}

/// Not the fork's (WR-613): whether the largest normal angle between `patch` and side
/// `i`'s surface along side `i`'s 3D curve over its natural interval is proved at most
/// `limit` ([`seam_angle_within`], at most `budget` piece bounds: [`CERTIFY_PIECES`] in
/// [`face_sided_patch`]); `false` on a free side, a side whose curve is no B-spline, or
/// where it is not proved within the budget.
///
/// [`seam_angle_within`]: crate::query::seam_bound::seam_angle_within
fn coons_side_within(
    k: &crate::kernel::Kernel,
    patch: &SmSurface,
    sides: &CoonsSides<'_, '_>,
    i: usize,
    limit: f64,
    budget: usize,
) -> Result<bool> {
    let (Some(Some(surface)), Some(curve)) = (sides.surfaces.get(i), sides.curves.get(i)) else {
        return Ok(false);
    };
    let Some(bs) = crate::query::seam_bound::curve_b_spline(curve) else {
        return Ok(false);
    };
    crate::query::seam_bound::seam_angle_within(
        k,
        bs,
        curve.natural_interval(),
        [patch, surface],
        limit,
        budget,
    )
}

/// Not the fork's (WR-613): on each side with a surface, a proved lower bound of the
/// largest normal angle between `patch` and the side's surface along the side's 3D curve
/// over its natural interval ([`seam_angle_lower_bound`]); `None` on a free side, a side
/// whose curve is no B-spline, or where nothing is proved.
///
/// [`seam_angle_lower_bound`]: crate::query::seam_bound::seam_angle_lower_bound
fn coons_side_lower_bounds(
    k: &crate::kernel::Kernel,
    patch: &BSplineSurface,
    sides: &CoonsSides<'_, '_>,
) -> Result<[Option<f64>; 4]> {
    let patch = SmSurface::from(patch.clone());
    let mut out = [None; 4];
    for (i, slot) in out.iter_mut().enumerate() {
        let (Some(Some(surface)), Some(curve)) = (sides.surfaces.get(i), sides.curves.get(i))
        else {
            continue;
        };
        let Some(bs) = crate::query::seam_bound::curve_b_spline(curve) else {
            continue;
        };
        *slot = crate::query::seam_bound::seam_angle_lower_bound(
            k,
            bs,
            curve.natural_interval(),
            [&patch, surface],
        )?;
    }
    Ok(out)
}

/// Not the fork's (WR-613): whether `cand` is proved within `limit` ([`seam_limit`]) on
/// every side with a surface: its proved upper bound of the largest normal angle there
/// over the whole side ([`coons_side_within`], at most `budget` piece bounds a side) is
/// at most `limit`. Where none is proved on such a side, the budget included, `cand` is
/// refused. The side reading highest (`cand_seams`) is
/// tried first, the likeliest to fail.
pub fn certified_within(
    k: &crate::kernel::Kernel,
    cand: &BSplineSurface,
    cand_seams: &[SideSeam; 4],
    limit: f64,
    sides: &CoonsSides<'_, '_>,
    budget: usize,
) -> Result<bool> {
    let mut order: Vec<(usize, f64)> = Vec::new();
    for (i, seam) in cand_seams.iter().enumerate() {
        if !matches!(sides.surfaces.get(i), Some(Some(_))) {
            continue;
        }
        match seam {
            SideSeam::Read(Some(r)) if *r <= limit => order.push((i, *r)),
            _ => return Ok(false),
        }
    }
    order.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
    let patch = SmSurface::from(cand.clone());
    for (i, _) in order {
        if !coons_side_within(k, &patch, sides, i, limit, budget)? {
            return Ok(false);
        }
    }
    Ok(true)
}
