// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::volume::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::volume::p2::*;
pub(crate) use ::solidcore_geometry5::surface::volume::p2::*;
use crate::methods::*;

use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd};
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::transform::Transform;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQRT};
use crate::surface::b_spline_volume::BSplineVolume;
use crate::surface::bend_volume::BendVolume;
use crate::surface::twist_volume::TwistVolume;
use crate::surface::unbend_volume::UnbendVolume;
use crate::topology::database_io::{
    DatabaseReader, DatabaseWriter, FileType, InputStream, MAX_READ_NESTING, NESTING_LIMIT_REASON,
};

use super::p1::{
    Discontinuities3d, EvalOptions, FindPvIntersect, Volume, VolumeKind, BEND_VOLUME_TYPE,
    B_SPLINE_VOLUME_TYPE, TRANSFORM_TYPE, TWIST_VOLUME_TYPE, UNBEND_VOLUME_TYPE, VOLUME_TYPE,
};

/// Methods of [`Volume`] that need more than its own crate has.
pub trait VolumeInGeometry8Part2: Sized {
    fn has_discontinuities(
        &self,
        k: &Kernel,
        disconts: Option<&mut Discontinuities3d>,
        calc_geometric: bool,
    ) -> Result<bool>;
}

impl VolumeInGeometry8Part2 for Volume {
    /// Whether this map or a compounded one has internal discontinuities
    /// (`HasDiscontinuities`). With `disconts` the details are written there: this
    /// map's, made "unaligned" (keeping the lower minimum continuity) when a next map
    /// has discontinuities.
    ///
    /// `calc_geometric` (upstream `bCalcGeometric`) is passed to the simple map and
    /// down the chain (without `disconts` the next maps get `false`, as upstream).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from an unported kind.
    fn has_discontinuities(
        &self,
        k: &Kernel,
        mut disconts: Option<&mut Discontinuities3d>,
        calc_geometric: bool,
    ) -> Result<bool> {
        // Pass the call along to the simple map
        let mut this_has =
            self.has_discontinuities_simple(k, disconts.as_deref_mut(), calc_geometric)?;

        if let Some(next) = self.next_map.as_deref() {
            if let Some(d) = disconts {
                let mut next_disconts = Discontinuities3d::new();
                let next_has =
                    next.has_discontinuities(k, Some(&mut next_disconts), calc_geometric)?;
                // when NextMap has discontinuities - assume unaligned discontinuities
                if next_has {
                    let a = d.min_continuity;
                    let b = next_disconts.min_continuity;
                    let min_cont: ContinuityType = if (a as i32) < (b as i32) { a } else { b };
                    d.set_unaligned();
                    d.has_discontinuities |= next_has;
                    d.min_continuity = min_cont;
                }
                // combine results
                this_has |= next_has;
                d.has_discontinuities = this_has;
            } else {
                this_has |= next.has_discontinuities(k, None, false)?;
            }
        }
        Ok(this_has)
    }
}
