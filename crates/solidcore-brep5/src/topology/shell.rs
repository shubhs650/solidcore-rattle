// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::shell` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::shell::*;
pub(crate) use ::solidcore_geometry4::topology::shell::*;
pub(crate) use ::solidcore_geometry6::topology::shell::*;
pub(crate) use ::solidcore_brep1::topology::shell::*;
pub(crate) use ::solidcore_brep2::topology::shell::*;
pub(crate) use ::solidcore_brep3::topology::shell::*;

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

// ---- SmShell::IsInnerShellOf ------------------------------------------------------------

/// `FALSE` of an `SmBoolean`.
pub(crate) use crate::error::SM_FALSE;
/// `TRUE` of an `SmBoolean`.
pub(crate) use crate::error::SM_TRUE;
/// `UNSURE` (`2`) of an `SmBoolean`.
pub(crate) use crate::error::SM_UNSURE;
