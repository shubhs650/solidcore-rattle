// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::api_projection` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::topology::api_projection::*;
use crate::methods::*;

use crate::blend::hcr::{Hcr, HcrOptions};
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::TopologyFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_INVALID_INPUT};
use crate::geom::assert_array::labels::{EDGEUSE_TYPE, EDGE_TYPE};
use crate::geom::attribute::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;
use crate::geom::tol::{zone_tol_3d, SmallTopoType, ZONE_TOL_3D};
use crate::kernel::Kernel;
use crate::math::{min2, Point3, Vec3, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest, ProjectionType};
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::api_files::add_curve_output_slots;
use crate::topology::brep::p1::{create_parallel_projection_curves, ParallelProjectionOptions};
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::Brep;
use crate::EntityRef;

/// `SmHCR sHCR(ctx, pBrep, view, approxTol, angTol, TRUE, FALSE)`, then
/// `ComputeGlobalVisibility` (its status returned) and
/// `GetVisibleCurves`.
fn visible_curves(
    k: &mut Kernel,
    brep: &Brep,
    view: &View<'_>,
    approx_tol: f64,
    ang_tol_rad: f64,
) -> Result<Vec<Curve>> {
    let opts = HcrOptions {
        approx_tol_3d: approx_tol,
        ang_tol_rad,
        display_seams: true,
        display_smooth_edges: false,
    };
    let mut state = ArenaNotifyState::default();
    let mut hcr = match *view {
        View::Vector(vector) => Hcr::new(k, &mut state.env(None), brep, &source_ref, vector, opts)?,
        View::Transform(transform) => {
            Hcr::with_transform(k, &mut state.env(None), brep, &source_ref, transform, opts)?
        }
    };
    hcr.compute_global_visibility(k)?;
    Ok(hcr.visible_curves().to_vec())
}

/// `SmApiProjectBrepOntoPlane`: the visible edges of `brep`, looking along
/// `-plane_normal` from beyond its box (`SmHCR` of the inverse of a plane through the
/// box centre moved back by the box diagonal), each projected parallel to
/// `-plane_normal` onto the plane through `plane_point` with normal `plane_normal` (any
/// length; it is unitized). The projections are appended to `out`; on an error `out`
/// is left as it was.
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` for no B-rep or a zero normal; those of the HCR and of the
/// curve projections.
pub fn project_brep_onto_plane(
    k: &mut Kernel,
    brep: Option<&Brep>,
    plane_point: Vec3,
    plane_normal: Vec3,
    out: &mut Vec<Option<Curve>>,
) -> Result<()> {
    let Some(brep) = brep else {
        return Err(SolidError::topology(OP, TopologyFailure::NoBrepGiven));
    };

    let plane_normal = unit_normal(plane_normal)?;

    let (bbox, length) = box_and_length(k, brep)?;

    let [_x, y, z] = plane_normal.make_unit_ortho_vectors(None)?;

    let plane_origin = bbox.mid() - plane_normal * length;

    let mut plane = Axis2Placement::default();
    // (status ignored upstream; fork 4803d6d passes it on: `SER`)
    plane.set_canonical(plane_origin, y, z)?;

    let invert_plane = plane.invert();

    let mut approx_tol = length * 1.0e-6;
    approx_tol = min2(approx_tol, brep.tolerance() * 0.1);
    let angle_tolerance_radians = 10.0 * PI / 180.0;

    let visible = visible_curves(
        k,
        brep,
        &View::Transform(&invert_plane),
        approx_tol,
        angle_tolerance_radians,
    )?;

    let direction = Vec3::new(-plane_normal.x, -plane_normal.y, -plane_normal.z);
    let size_on_entry = out.len();

    for curve in &visible {
        match plane_projection(k, curve, plane_point, plane_normal, direction) {
            Ok(projected) => out.push(Some(projected)),
            Err(e) => {
                // Drop this call's curves rather than return a partial projection.
                out.truncate(size_on_entry);
                return Err(e);
            }
        }
    }
    Ok(())
}

/// `SmApiCreateSilhouetteCurves`: copies of the visible edge and silhouette curves of
/// `brep` looking along `plane_normal` (any length; it is unitized), appended to `out`
/// in new output slots. `plane_point` is unused (upstream only draws it). On an error
/// `out` is left as it was.
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` for a zero normal; [`SolidError::InvalidInput`] for no B-rep
/// (upstream dereferences it); those of the HCR, of the output slots and of the curve
/// copies.
pub fn create_silhouette_curves(
    k: &mut Kernel,
    brep: Option<&Brep>,
    plane_point: Vec3,
    plane_normal: Vec3,
    out: &mut Vec<Option<Curve>>,
) -> Result<()> {
    let _ = plane_point; // only referenced inside SM_DEBUG_CODE draw upstream

    let plane_normal = unit_normal(plane_normal)?;

    let brep =
        brep.ok_or_else(|| SolidError::invalid_input(OP, "silhouette curves: null B-rep"))?;
    let (_, length) = box_and_length(k, brep)?;

    let approx_tol = length * 1.0e-4;
    let angle_tolerance_radians = 10.0 * PI / 180.0;

    let hcr_curves = visible_curves(
        k,
        brep,
        &View::Vector(plane_normal),
        approx_tol,
        angle_tolerance_radians,
    )?;

    let start_size = out.len();
    add_curve_output_slots(out, hcr_curves.len() as u64)?;
    for (ii, curve) in hcr_curves.iter().enumerate() {
        match curve.copy(k) {
            Ok(copy) => {
                if let Some(slot) = out.get_mut(start_size + ii) {
                    *slot = Some(copy);
                }
            }
            Err(e) => {
                out.truncate(start_size);
                return Err(e);
            }
        }
    }
    Ok(())
}

/// `SmApiProjectCurve(SmBrep*, SmBSplineCurve*, ..)`: the 3D curves of `curve` projected
/// along `projection_vector` onto the faces of `brep` (`CreateParallelProjectionCurves`
/// with its defaults), appended to `out` in new output slots. On an error, including a
/// projection that makes no curve, `out` is left as it was.
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` for no B-rep or curve; `SM_ERR` for no projected curve; those
/// of [`create_parallel_projection_curves`] and of the output slots.
pub fn project_curve_onto_brep(
    k: &Kernel,
    brep: Option<&mut Brep>,
    curve: Option<&BSplineCurve>,
    projection_vector: Vec3,
    out: &mut Vec<Option<Curve>>,
) -> Result<()> {
    let Some(brep) = brep else {
        return Err(SolidError::topology(OP, TopologyFailure::NoBrepGiven));
    };
    let Some(curve) = curve else {
        return Err(SolidError::topology(OP, TopologyFailure::NoCurveGiven));
    };

    // The kernel resets its output array. Keep caller-owned curves out of it.
    // (`CreateParallelProjectionCurves` takes the curve as an SmCurve)
    let curve = Curve::from(curve.clone_exact());
    let projected = create_parallel_projection_curves(
        k,
        brep,
        &curve,
        projection_vector,
        &ParallelProjectionOptions {
            want_3d: true,
            ..ParallelProjectionOptions::default()
        },
    )?
    .curves_3d
    .unwrap_or_default();

    // check result
    if projected.is_empty() {
        return Err(SolidError::topology(OP, TopologyFailure::NoProjectedCurves));
    }

    let start_size = out.len();
    add_curve_output_slots(out, projected.len() as u64)?;
    for (ii, c) in projected.into_iter().enumerate() {
        if let Some(slot) = out.get_mut(start_size + ii) {
            *slot = Some(c);
        }
    }
    Ok(())
}
