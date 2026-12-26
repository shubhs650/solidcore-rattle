// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::trimming_tools` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep1::topology::trimming_tools::*;
pub(crate) use ::solidcore_brep2::topology::trimming_tools::*;
pub(crate) use ::solidcore_brep6::topology::trimming_tools::*;


use crate::math::det;
use std::borrow::Cow;

use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    EntityRef, Failure, Result, SolidError, SM_ERR_INVALID_INPUT, SM_ERR_NULL_POINTER,
};
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::point_set::{PointContainment, PointSequence};
use crate::geom::tol::{self, SmallTopoType, ZONE_TOL_3D};
use crate::geom::tools::find_first_point_within_tol_to_pnt;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve::{BSplineCurve, CanonicalData};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::p2::IsoCurveOptions;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as fp2;
use crate::topology::loopuse as lu1;
use crate::topology::vertexuse as vu1;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId, RegionId};

/// `SmBrep::MakeFacesWithCurves(region, loops, 3d curves, NULL, ...)` (unit
/// `topology.brep_p8`). Each new face owns its surface under the caller's face identity,
/// as [`make_face_with_curves`].
fn make_faces_with_curves(
    k: &mut Kernel,
    b: &mut Brep,
    region: RegionId,
    input: TrimInput,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
) -> Result<Vec<FaceId>> {
    let TrimInput {
        loop_counts,
        curves,
        orientations,
        loop_points,
        surface,
        uv_domain,
        surface_orientation,
    } = input;
    let curves_input = crate::topology::brep::p7::FaceCurvesInput {
        loops: loop_counts,
        curves_3d: Some(curves.into_iter().map(Some).collect()),
        uv_curves: None,
        orientations,
        loop_points,
    };
    let key_of = env.key_of;
    let face_ref = |f: FaceId| key_of(EntityRef::Face(f));
    let mut marks = crate::topology::topology_traverser::Marks::default();
    let mut fenv = crate::topology::brep::p8::FaceBuildEnv {
        env,
        marks: &mut marks,
        this_face: &face_ref,
    };
    let made = crate::topology::brep::p8::make_faces_with_curves(
        k,
        b,
        Some(region),
        curves_input,
        surface,
        &uv_domain,
        surface_orientation,
        &mut fenv,
    )?;
    Ok(made.faces)
}

use crate::topology::brep::p1::HealLoopHandle;

/// Consuming ORIGINAL-surface successor for the live cliff caller. The G1 path
/// retains the actual installed face even when later UV repair/checking fails.
/// Uses the native cliff flags: first loop outer, loops not pre-oriented, no seam split.
/// Non-G1 inputs therefore fail the native early check and are destroyed.
#[allow(clippy::too_many_arguments, clippy::fn_params_excessive_bools)]
pub fn trim_surface_with_model_space_curves_transfer(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    tol_3d: f64,
    input: TrimCurvesInput,
    transfer: &mut TrimSurfaceTransfer,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
) -> Result<Vec<FaceId>> {
    trim_surface_impl(
        k,
        b,
        region,
        tol_3d,
        input,
        TrimSurfaceBackend::Retained(transfer),
        true,
        false,
        false,
        env,
    )
}

/// `TrimSurfaceWithModelSpaceCurves` (region overload): trims `input.surface` with the
/// model-space curve loops of `input` into one face (a G1 surface) or several (split at
/// its creases) in `region`, splits them at the surface seams when `may_cross_seam`,
/// repairs their trim loops (tiny UV gaps; loop order when `oriented_correctly`, else
/// backwards seam curves and loop orientations) and checks them with
/// [`check_faces`]. Returns the new faces. `first_is_outer` is only asserted upstream.
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` without region or when the region is not in the B-rep; `SM_ERR`
/// for a surface that is not G1 when the loops are not oriented correctly; those of the
/// callees; [`SolidError::Unported`] (`SmBrep::SetTolerance` and the face builders).
#[allow(clippy::fn_params_excessive_bools)]
pub fn trim_surface_with_model_space_curves(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    tol_3d: f64,
    input: TrimInput,
    first_is_outer: bool,
    oriented_correctly: bool,
    may_cross_seam: bool,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
) -> Result<Vec<FaceId>> {
    let TrimInput {
        loop_counts,
        curves,
        orientations,
        loop_points,
        surface,
        uv_domain,
        surface_orientation,
    } = input;
    trim_surface_impl(
        k,
        b,
        region,
        tol_3d,
        TrimCurvesInput {
            loop_counts,
            curves,
            orientations,
            loop_points,
            uv_domain,
            surface_orientation,
        },
        TrimSurfaceBackend::Legacy(Box::new(surface)),
        first_is_outer,
        oriented_correctly,
        may_cross_seam,
        env,
    )
}

#[allow(clippy::too_many_arguments, clippy::fn_params_excessive_bools)]
fn trim_surface_impl(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    tol_3d: f64,
    input: TrimCurvesInput,
    mut surface: TrimSurfaceBackend<'_>,
    first_is_outer: bool,
    oriented_correctly: bool,
    may_cross_seam: bool,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
) -> Result<Vec<FaceId>> {
    // Native SmObjDelete/SmObjsDelete remain active through these early checks.
    let early = (|| {
        let region = region.ok_or_else(|| {
            failure_with_status(TopologyFailure::NoRegionGiven, SM_ERR_NULL_POINTER)
        })?;
        if !b.region(region)?.in_brep {
            return Err(failure_with_status(
                TopologyFailure::NotInBrep,
                SM_ERR_NULL_POINTER,
            ));
        }
        let _ = first_is_outer; // SM_ASSERT only
        brep_set_tolerance(k, b, tol_3d)?;
        let g1_surface = surface_continuity_check(k, surface.surface()?)?;
        if !g1_surface && !oriented_correctly {
            return Err(failure(TopologyFailure::UnorientedLoopsOnNonG1Surface));
        }
        Ok((region, g1_surface))
    })();
    let (region, g1_surface) = match early {
        Ok(result) => result,
        Err(error) => {
            drop(input);
            surface.destroy_early();
            return Err(error);
        }
    };
    // Native clears the temporary cleanup immediately before MakeFace(s).
    let mut new_faces = match surface {
        TrimSurfaceBackend::Legacy(surface) => {
            let input = TrimInput {
                loop_counts: input.loop_counts,
                curves: input.curves,
                orientations: input.orientations,
                loop_points: input.loop_points,
                surface: *surface,
                uv_domain: input.uv_domain,
                surface_orientation: input.surface_orientation,
            };
            if g1_surface {
                vec![make_face_with_curves(k, b, region, input, env)?]
            } else {
                let faces = make_faces_with_curves(k, b, region, input, env)?;
                for &f in &faces {
                    clear_uv_trim_curves(b, f)?;
                }
                faces
            }
        }
        TrimSurfaceBackend::Retained(transfer) => {
            // Only the fixed cliff entry uses this backend. Its early native
            // !G1 && !oriented check already rejected non-G1 surfaces.
            debug_assert!(g1_surface);
            let key_of = env.key_of;
            let mut made = crate::topology::brep::p7::NewFace::default();
            crate::topology::brep::p7::make_face_with_curves_transfer(
                k,
                b,
                Some(region),
                crate::topology::brep::p7::FaceCurvesInput {
                    loops: input.loop_counts,
                    curves_3d: Some(input.curves.into_iter().map(Some).collect()),
                    uv_curves: None,
                    orientations: input.orientations,
                    loop_points: input.loop_points,
                },
                transfer
                    .transfer
                    .as_mut()
                    .ok_or_else(|| broken_link(SURFACE_CHECKED))?,
                &input.uv_domain,
                input.surface_orientation,
                None,
                &|face| key_of(EntityRef::Face(face)),
                env,
                &mut made,
            )?;
            vec![made
                .face
                .ok_or_else(|| SolidError::invalid_input(OP, "MakeFaceWithCurves made no face"))?]
        }
    };

    // when warned - split all new faces at seam boundaries
    if may_cross_seam {
        let mut split_faces = Vec::new();
        for ii in 0..new_faces.len() {
            let f = *new_faces.get(ii).ok_or_else(|| null("face index"))?;
            let this_split = split_at_seams(k, b, f)?;
            split_faces.extend(this_split);
        }
        new_faces.extend(split_faces);
    }

    // for every new face - fix up known common problems
    for &f in &new_faces {
        if !face_uv_curves_present(b, f)? {
            create_uv_trim_curves(k, b, f)?;
        }
        if oriented_correctly {
            fix_face_tiny_parameter_space_gaps(k, b, f, ZONE_TOL_3D / 10.0)?;
            fix_trim_loop_order(k, b, f)?;
        } else {
            fix_backwards_outer_loop_on_seam(k, b, f)?;
            fix_face_tiny_parameter_space_gaps(k, b, f, ZONE_TOL_3D / 10.0)?;
            fix_face_loop_orientations(k, b, f)?;
        }
    }

    // all done
    check_faces(k, b, &new_faces, tol_3d, None)?;
    Ok(new_faces)
}
