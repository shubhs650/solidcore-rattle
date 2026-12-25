// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::mirror` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::matrix::Matrix;
use crate::kernel::Kernel;
use crate::math::{Vec3, EFF_ZERO, EFF_ZERO_RAD, HALF_PI};
use crate::surface::implicit::AnalyticSupport;
use crate::surface::surface::p2::{Surface, SurfaceKind};
use crate::topology::brep::p1::{
    curve_owners, reverse_reflection_edgeuses, surface_owners, swap_reflection_shells,
    SetRegionVoidType,
};
use crate::topology::brep::p5::brep_faces;
use crate::topology::brep::p5::brep_regions;
use crate::topology::brep::p5::brep_vertices;
use crate::topology::brep::p5::notify_edge_pre_edit;
use crate::topology::brep::p5::notify_face_pre_edit;
use crate::topology::brep::p5::notify_pre_edit;
use crate::topology::brep::p5::notify_vertex_pre_edit;
use crate::topology::brep::p5::plain_edit;
use crate::topology::brep::p5::replace_surface;
use crate::topology::brep::p5::set_edge_curve_owner;
use crate::topology::brep::p5::set_joined_edge_curve;
use crate::topology::brep::p5::set_vertex_point;
use crate::topology::brep::p5::transform_ahead_of_mirror;
use crate::topology::brep::p5::transform_owner_key;
use crate::topology::brep::p5::transform_with_notifications;
use crate::topology::brep::p5::with_notifications;
use crate::topology::brep::p5::EditNotifyEnv;
use crate::topology::brep::validation::CheckLevel;
use crate::topology::Brep;
use crate::EntityRef;

pub const OP: &str = "topology::brep::mirror::mirror";

/// Not upstream (#26246): the mirror image of the torus `source` on `mirrored`, its NURB
/// reflected: the torus at the mirrored origin, in the frame of the mirrored x and y axes (its
/// axis is then against the image of the old one, so the sweep still runs positively about
/// it), with the source's radii. `None` where `source` is no torus, or the torus does not prove on the
/// reflected NURB ([`AnalyticSupport::build_unless_found_stands`]).
///
/// # Errors
///
/// An unported or cancelled error of [`AnalyticSupport::build_unless_found_stands`].
pub fn mirrored_torus(
    k: &Kernel,
    source: &Surface,
    mirrored: &Surface,
    mirror_plane: &Axis2Placement,
) -> Result<Option<Surface>> {
    let (
        Some(AnalyticSupport::Torus {
            placement,
            major_radius,
            minor_radius,
        }),
        SurfaceKind::BSpline(form),
    ) = (AnalyticSupport::of(source), mirrored.kind())
    else {
        return Ok(None);
    };
    // the z axis is x cross y of the images: the reflection turns the sweep round, and the
    // frame's axis with it
    let support = AnalyticSupport::Torus {
        placement: Axis2Placement::new(
            mirror_plane.mirror_point(placement.origin()),
            mirror_plane.mirror_vector(placement.x_axis()),
            mirror_plane.mirror_vector(placement.y_axis()),
        ),
        major_radius,
        minor_radius,
    };
    // (with no surface found beforehand: `None` unless the torus proves)
    support.build_unless_found_stands(k, form, None)
}

/// Makes the NURB of every analytic face surface that has none. Upstream's first
/// `SmBSplineSurface::CalculateBoundingBox` makes it through the virtual
/// `GetOrCreateGwNurbPointer` (`FindAndSetInfiniteRegion` calls it); the port's bounding
/// box is a `const` method that returns `SM_ERR` instead (finding
/// `query.brep--boolean-results-need-their-analytic-nurbs`), so the NURBs are made here,
/// where upstream makes them, just before that call.
pub fn make_missing_nurbs(k: &Kernel, b: &mut Brep) -> Result<()> {
    for f in brep_faces(b)? {
        let Some(surface) = b.face_mut(f)?.surface.as_mut() else {
            continue;
        };
        match surface.kind_mut() {
            SurfaceKind::Plane(s) if s.base().gw_nurb().is_none() => s.make_nurb()?,
            SurfaceKind::Cone(s) if s.rev().base().gw_nurb().is_none() => s.make_nurb(k)?,
            SurfaceKind::Sphere(s) if s.base().base().gw_nurb().is_none() => s.make_nurb(k)?,
            SurfaceKind::Torus(s) if s.base().base().gw_nurb().is_none() => s.make_nurb(k)?,
            SurfaceKind::SurfOfRevolution(s) if s.base().gw_nurb().is_none() => s.make_nurb(k)?,
            SurfaceKind::SurfOfExtrusion(s) if s.base().gw_nurb().is_none() => s.make_nurb(k)?,
            _ => {}
        }
    }
    Ok(())
}

/// Keeps the status of a step whose `SmStatus` upstream folds in with `std::max`:
/// `worst` holds the error with the largest status code so far (the first one on a
/// tie). Unported dependencies and preparation requests still propagate.
pub fn fold_status(worst: &mut Option<SolidError>, r: Result<()>) -> Result<()> {
    let Err(e) = r else { return Ok(()) };
    if e.is_unported_or_cancelled() || matches!(e, SolidError::PreparationRequired { .. }) {
        return Err(e);
    }
    let code = |e: &SolidError| e.sm_status().unwrap_or(crate::error::SM_ERR);
    if worst.as_ref().is_none_or(|w| code(&e) > code(w)) {
        *worst = Some(e);
    }
    Ok(())
}
