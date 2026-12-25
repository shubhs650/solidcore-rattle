// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::surfaces` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_custom_solver::InitialValues;
use crate::blend::fillet_custom_solver::JacobianLoad;
use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::blend::fillet_geom::p1::{FilletGeom, FilletGeomId};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::ExtentNd;
use crate::geom::extent2d::Extent2d;
use crate::geom::matrix::Matrix;
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::Kernel;
use crate::surface::surface::Surface;
use crate::topology::{Brep, EdgeuseId};

use super::p1::OffsetSurfaceSlot;
use super::p1::RolloverGuesses;
use crate::math::Point2;

/// The transient keys of a lent geometry's offset surfaces while the solver holds
/// them; they never leave a lending scope.
pub const SELECTED_KEYS: [u64; 2] = [u64::MAX - 1, u64::MAX];

/// What [`FilletSolver::lend_geometry_surfaces`] replaced, for
/// [`FilletSolver::return_geometry_surfaces`].
#[must_use]
pub struct LentSurfaces {
    /// The geometry for the surfaces before the scope (`pSavedFG` / `pBackupFG`).
    pub saved_fg: Option<FilletGeomId>,
    /// That geometry's tangent-rollover guesses.
    pub saved_rollover: Option<(FilletGeomId, RolloverGuesses)>,
    /// The enclosing scope's lent geometry and surfaces, when this scope lent other
    /// surfaces; `None` when the geometry's surfaces were already lent.
    pub enclosing: Option<(Option<FilletGeomId>, [Option<OffsetSurfaceSlot>; 2])>,
}
