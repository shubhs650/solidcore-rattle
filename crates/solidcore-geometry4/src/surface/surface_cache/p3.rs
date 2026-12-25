// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_cache::p3` has in this crate, besides all that the crates below have under this name.


use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::tree::{
    AuxDataType, NodeClass, NodeData, NodeGeomType, NodeId, SplitDir, SurfaceAux, Tree, TreeNode,
    TreeOwner,
};
use crate::math::Point2;
use crate::nurbs::b_spline_surface::{BSplineSurface, BoundingBoxRequest, SurfParamType};
use crate::nurbs::nurbs_srf::split_srf;
use crate::nurbs::srf_basic::Direction;
use crate::nurbs::srf_basic::Surface as NurbSurface;

use crate::geom::geom_utility::p2::ContinuityType;

use super::p1::invalid;
use super::p1::BezierAux2d;
use super::p1::BezierPatch;
use super::p1::FaceContainment;
use super::p2::create_bezier_patch_block;

pub const OP_FIND: &str = "surface::surface_cache::p3::SurfaceCache::find_uv_nodes";
pub const OP_NODE: &str = "surface::surface_cache::p3::SurfaceCache::subdivide_node";
pub const OP_TOL: &str = "surface::surface_cache::p3::SurfaceCache::subdivide_to_tolerances";
pub const OP_BASE: &str = "surface::surface_cache::p3::SurfaceCache::build_tree_base";
pub const OP_GET: &str = "surface::surface_cache::p3::SurfaceCache::get_tree";

/// Deepest `SubdivideToTolerances` recursion the port follows (see the module
/// deviations).
pub const MAX_SUBDIVISION_DEPTH: u32 = 512;

/// Most tree nodes `SubdivideToTolerances` splits up to (see the module deviations):
/// `2^22` on 64-bit targets, twice the 2 014 255 nodes upstream makes for the trimmed
/// cache of a `1e-4`-scale face in the `topology.edgeuse_p3` fixtures (a generated
/// `surface.surface_p1` case at `1e-4` scale needs more than `2^18`).
#[cfg(target_pointer_width = "64")]
pub const MAX_SUBDIVISION_NODES: usize = 1 << 22;

/// Most tree nodes `SubdivideToTolerances` splits up to (see the module deviations):
/// `2^20` on 32-bit targets (wasm32), about 1.7 GB of Bezier patches, as much as a
/// 4 GB address space holds.
#[cfg(not(target_pointer_width = "64"))]
pub const MAX_SUBDIVISION_NODES: usize = 1 << 20;

/// `SM_SS_UMIN` .. `SM_SS_VMAX`: the singular sides of a surface.
pub const SS_UMIN: u32 = 1;
pub const SS_VMIN: u32 = 2;
pub const SS_UMAX: u32 = 4;
pub const SS_VMAX: u32 = 8;

/// The first generation of a tree ([`SurfaceCache::build_tree_base`]).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TreeBase {
    /// `rNodes`: the first generation nodes, v index fastest.
    pub nodes: Vec<NodeId>,
    /// `rl1stGenerationUCount`: their number of u entries.
    pub u_count: usize,
    /// `rl1stGenerationVCount`: their number of v entries.
    pub v_count: usize,
}

/// `SmBSplineSurface sBSS(pBezier, TRUE, ..)`: a borrowed B-spline over a Bezier patch.
pub fn bss_of(bezier: &NurbSurface) -> BSplineSurface {
    BSplineSurface::from_nurb(bezier.clone(), true)
}

/// `sm_InitNurbSurfaceMemory` with the sizes of `like` on zero-filled block memory.
pub fn zeroed_like(like: &NurbSurface) -> Result<NurbSurface> {
    let (p, q) = like.degrees();
    let (knu, knv) = like.knot_vectors()?;
    crate::nurbs::nurbs_srf::allocate_nurb_surface(
        like.n(),
        like.m(),
        p,
        q,
        knu.last_index(),
        knv.last_index(),
    )
}

/// Ignores the status of a call, except [`SolidError::Unported`].
pub fn ignore<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}
