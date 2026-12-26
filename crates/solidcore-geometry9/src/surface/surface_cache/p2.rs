// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_cache::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface_cache::p2::*;
pub(crate) use ::solidcore_geometry6::surface::surface_cache::p2::*;
pub(crate) use ::solidcore_geometry8::surface::surface_cache::p2::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::curve::iso_curve::IsoCurve;
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::tree::{
    AuxDataType, NodeClass, NodeData, NodeGeomType, NodeId, SplitDir, SurfaceAux, TreeNode,
};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface::{BoundingBoxRequest, SurfParamType};
use crate::nurbs::knots::Side;
use crate::nurbs::nurbs_srf::{
    compute_net_constants, compute_surf_constants, decompose_srf, ConstantsRequest, PointEvaluator,
};
use crate::nurbs::srf_basic::Surface as NurbSurface;
use crate::surface::surface::{Surface, SurfaceKind};

use super::p1::{
    bspline_of, calculate_bounding_box, compute_bezier_approximation, cull_array, invalid,
    AltCacheKey, AltSrfCache, AltSrfCacheType, BezierAux2d, PatchBoundaryBoundingPlanes,
    SurfaceCache, MAX_ALT_CACHES, PB_SAMPLE_COUNT,
};

/// Methods of [`PatchBoundaryBoundingPlanes`] that need more than its own crate has.
pub trait PatchBoundaryBoundingPlanesInGeometry9Part2: Sized {
    fn nth_bounding_plane(
        &mut self,
        k: &Kernel,
        surface: &Surface,
        index: usize,
    ) -> Result<NthBoundingPlane>;
}

impl PatchBoundaryBoundingPlanesInGeometry9Part2 for PatchBoundaryBoundingPlanes {
    /// The bounding plane of boundary `index` (`0` = minimum v, `1` = maximum u, `2` =
    /// maximum v, `3` = minimum u) of `surface`, computing the planes first when they
    /// are not computed yet (`GetNthBoundingPlane`). A failing computation gives "no
    /// plane" (and is retried by the next call).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an index above 3 (upstream reads past its arrays);
    /// [`SolidError::Unported`] from the plane computation.
    fn nth_bounding_plane(
        &mut self,
        k: &Kernel,
        surface: &Surface,
        index: usize,
    ) -> Result<NthBoundingPlane> {
        // init output
        let mut out = NthBoundingPlane {
            plane_exists: false,
            boundary_degenerate: false,
            plane: None,
        };

        if !self.are_planes_computed() {
            // Does not seem to make sense crash in a boxtest-like function:
            match self.compute_bounding_planes(k, surface) {
                Ok(()) => {}
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => return Ok(out),
            }
        }

        if index >= 4 {
            return Err(invalid(OP_NTH, "bounding plane index above 3"));
        }

        match self.plane(index) {
            None => {
                out.boundary_degenerate = self.is_boundary_degenerate(index);
                Ok(out)
            }
            Some((base_point, normal, sample_points, tolerance)) => {
                // set output
                out.plane = Some(BoundingPlane {
                    base_point,
                    normal,
                    sample_points,
                    tolerance,
                });
                out.plane_exists = true;
                Ok(out)
            }
        }
    }
}
