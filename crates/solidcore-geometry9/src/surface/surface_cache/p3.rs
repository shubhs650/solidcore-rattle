// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_cache::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface_cache::p3::*;
pub(crate) use ::solidcore_geometry6::surface::surface_cache::p3::*;
pub(crate) use ::solidcore_geometry8::surface::surface_cache::p3::*;
use crate::methods::*;

use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::tree::{
    AuxDataType, NodeClass, NodeData, NodeGeomType, NodeId, SplitDir, SurfaceAux, Tree, TreeNode,
    TreeOwner,
};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_surface::{BSplineSurface, BoundingBoxRequest, SurfParamType};
use crate::nurbs::nurbs_srf::split_srf;
use crate::nurbs::srf_basic::Direction;
use crate::nurbs::srf_basic::Surface as NurbSurface;
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface::{Surface, SurfaceKind};

use crate::geom::geom_utility::p2::ContinuityType;

use super::p1::{
    bspline_of, compute_bezier_approximation_memo, invalid, BezierAux2d, BezierPatch,
    FaceContainment, SurfaceCache,
};
use super::p2::{
    create_approximate_bezier_patch_block, create_bezier_patch_block, ToleranceTester,
};

/// Methods of [`SurfaceCache`] that need more than its own crate has.
pub trait SurfaceCacheInGeometry9Part2<O: Copy + PartialEq>: Sized {
    fn subdivide_to_tolerances(&mut self, k: &Kernel, node: NodeId, depth: u32) -> Result<()>;
}

impl<O: Copy + PartialEq> SurfaceCacheInGeometry9Part2<O> for SurfaceCache<O> {
    /// Splits `node` until every leaf below it meets the tessellation tolerances
    /// (`SubdivideToTolerances`): a node failing a test is split in one pass along the
    /// tessellation splits ([`SurfaceCache::subdivide_by_block`], when the turning
    /// angle allows it on a node with a subdivision surface) or in two
    /// ([`SurfaceCache::subdivide_node`]) and its children are subdivided in turn; a
    /// node's box becomes the union of its children's, and for approximated patches the
    /// pseudo box too. `depth` is the recursion depth (0 at the call).
    ///
    /// # Errors
    ///
    /// `InvalidInput` past [`MAX_SUBDIVISION_DEPTH`] levels or [`MAX_SUBDIVISION_NODES`]
    /// nodes; the errors of the tolerance test, the block subdivision and
    /// [`SurfaceCache::subdivide_node`].
    fn subdivide_to_tolerances(&mut self, k: &Kernel, node: NodeId, depth: u32) -> Result<()> {
        self.subdivide_to_tolerances_with(k, node, depth, &mut |c, k, n| {
            c.test_against_tolerances(k, n)
        })
    }
}
