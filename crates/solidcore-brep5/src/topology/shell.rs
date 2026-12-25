// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::shell` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep3::topology::shell::*;

use crate::error::topology::TopologyFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::context::{with_mark_lock, ALL_MARKS};
use crate::geom::object::Shape;
use crate::kernel::Kernel;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::topology::proto_topology::p1::owning_topology;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceuseId, Region, RegionId, Shell, ShellId, VertexId, VertexuseId,
};

/// Whether a shell fits within `tolerance` (`SmShell::IsDegenerate`).
/// `None` retains the native default `EFF_ZERO`, independently of zone tolerance.
///
/// # Errors
/// Invalid graph references, an undefined native pointer access, or an unported
/// bounding-box dependency. Ordinary native box errors retain the partial box.
pub fn shell_is_degenerate(
    kernel: &mut Kernel,
    brep: &Brep,
    id: ShellId,
    tolerance: Option<f64>,
) -> Result<bool> {
    if brep.shell(id)?.is_vertex_shell() {
        return Ok(true);
    }
    let bounds = shell_bounds_for_degeneracy(kernel, brep, id)?;
    // Native IsDegenerate deliberately ignores CalculateBoundingBox's status.
    Ok(bounds.is_point_sized(tolerance.unwrap_or(crate::math::EFF_ZERO)))
}

/// Whether a region fits within `tolerance` (`SmRegion::IsDegenerate`).
/// `None` retains the native default `EFF_ZERO`.
///
/// # Errors
/// Invalid graph references or an unported bounding-box dependency. Ordinary
/// native box errors are ignored while retaining the initialized/partial box.
pub fn region_is_degenerate(
    kernel: &mut Kernel,
    brep: &Brep,
    id: RegionId,
    tolerance: Option<f64>,
) -> Result<bool> {
    let bounds = region_bounds_for_degeneracy(kernel, brep, id)?;
    Ok(bounds.is_point_sized(tolerance.unwrap_or(crate::math::EFF_ZERO)))
}

// SmRegion/SmShell::CalculateBoundingBox (unit query.face_p1) with the default
// bTight = FALSE. The IsDegenerate callers ignore a native failure status and read
// the partial union of the children before the failing one; missing dependencies
// and unsafe native graph accesses still propagate.
fn region_bounds_for_degeneracy(
    kernel: &mut Kernel,
    brep: &Brep,
    id: RegionId,
) -> Result<crate::geom::extent3d::Extent3d> {
    let mut bounds = crate::geom::extent3d::Extent3d::new();
    let status = crate::query::face::p1::calculate_region_bounding_box_into(
        kernel,
        brep,
        id,
        false,
        &mut bounds,
    );
    native_bounds(bounds, status)
}

fn shell_bounds_for_degeneracy(
    kernel: &mut Kernel,
    brep: &Brep,
    id: ShellId,
) -> Result<crate::geom::extent3d::Extent3d> {
    let mut bounds = crate::geom::extent3d::Extent3d::new();
    let status = crate::query::face::p1::calculate_shell_bounding_box_into(
        kernel,
        brep,
        id,
        false,
        &mut bounds,
    );
    native_bounds(bounds, status)
}

/// Prepared boundary faces, bounding box, and lazily built ray [`Shape`] of a single shell,
/// shared across repeated ray fires against that unchanged shell (e.g. `nest_shells` and
/// `nest_closed_shells_as_cavities`).
pub struct ShellRayTarget {
    pub brep_id: crate::topology::BrepId,
    pub shell_id: ShellId,
    pub faces: Vec<crate::geom::object::FaceKey>,
    pub bbox: Option<crate::geom::extent3d::Extent3d>,
    pub shape: Option<Shape>,
}

impl ShellRayTarget {
    /// Collect `shell_id`'s distinct boundary faces and their union bounding box once.
    /// The spatial [`Shape`] is deferred until the first ray that passes the box filter.
    pub fn new(
        kernel: &mut Kernel,
        brep: &mut Brep,
        brep_id: crate::topology::BrepId,
        shell_id: ShellId,
    ) -> Result<Self> {
        let faces = ray_faces(kernel, brep, brep_id, shell_id)?;
        let mut bbox = crate::geom::extent3d::Extent3d::new();
        let mut bbox_ok = true;
        for &(_, face) in &faces {
            let mut fb = match crate::query::face::p1::calculate_bounding_box(
                kernel, &mut *brep, face, false,
            ) {
                Ok(fb) if !fb.has_negative_volume() && fb.is_defined() && fb.is_bounded() => fb,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Ok(_) | Err(_) => {
                    bbox_ok = false;
                    break;
                }
            };
            // A fitted procedural definition (`ProceduralSweep`, `ProceduralBlend`) stores a
            // B-spline net approximating the true surface within `def.bound()`, which
            // `calculate_bounding_box` does not include. Expand by that certified bound, or
            // fall back to uncullable (`bbox = None`) if the bound is unavailable or non-finite.
            if let Some(surface) = brep.face(face).ok().and_then(|f| f.surface.as_ref()) {
                if let Some(def) = surface.procedural_definition() {
                    let bound = def.bound();
                    if bound.is_finite() && bound >= 0.0 {
                        fb.expand_absolute(bound);
                    } else {
                        bbox_ok = false;
                        break;
                    }
                } else if surface.net_is_fitted() {
                    bbox_ok = false;
                    break;
                }
            } else {
                bbox_ok = false;
                break;
            }
            if fb.has_negative_volume() || !fb.is_defined() || !fb.is_bounded() {
                bbox_ok = false;
                break;
            }
            bbox = bbox.union(&fb);
        }
        Ok(Self {
            brep_id,
            shell_id,
            faces,
            bbox: bbox_ok.then_some(bbox),
            shape: None,
        })
    }

    /// Whether `point` lies within `tol` of this shell's boundary bounding box (or the box
    /// could not be bounded). Returns `false` when the shell has no boundary faces or `point`
    /// lies strictly outside the bounded box.
    #[must_use]
    pub fn may_contain(&self, point: crate::math::Point3, tol: f64) -> bool {
        if self.faces.is_empty() {
            return false;
        }
        match self.bbox {
            Some(b) => {
                !b.has_negative_volume()
                    && (!tol.is_finite() || tol < 0.0 || b.contains_point(point, tol))
            }
            None => true,
        }
    }
}

// ---- SmShell::IsInnerShellOf ------------------------------------------------------------

/// `FALSE` of an `SmBoolean`.
pub use crate::error::SM_FALSE;
/// `TRUE` of an `SmBoolean`.
pub use crate::error::SM_TRUE;
/// `UNSURE` (`2`) of an `SmBoolean`.
pub use crate::error::SM_UNSURE;
