// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_cache::p2` has in this crate, besides all that the crates below have under this name.


use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::tree::{
    AuxDataType, NodeClass, NodeData, NodeGeomType, NodeId, SplitDir, SurfaceAux, TreeNode,
};
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface::{BoundingBoxRequest, SurfParamType};
use crate::nurbs::knots::Side;
use crate::nurbs::nurbs_srf::{
    compute_net_constants, compute_surf_constants, decompose_srf, ConstantsRequest, PointEvaluator,
};
use crate::nurbs::srf_basic::Surface as NurbSurface;

use super::p1::cull_array;
use super::p1::invalid;
use super::p1::AltCacheKey;
use super::p1::AltSrfCacheType;
use super::p1::BezierAux2d;
use super::p1::MAX_ALT_CACHES;
use super::p1::PB_SAMPLE_COUNT;

pub const OP_NTH: &str = "surface::surface_cache::p2::PatchBoundaryBoundingPlanes::nth_bounding_plane";
pub const OP_ADD: &str = "surface::surface_cache::p2::SurfaceCache::add_curves_to_cache";
pub const OP_TEST: &str = "surface::surface_cache::p2::SurfaceCache::test_against_tolerances";
pub const OP_BLOCK: &str = "surface::surface_cache::p2::SurfaceCache::subdivide_by_block";
const OP_BEZ_BLOCK: &str = "surface::surface_cache::p2::create_bezier_patch_block";
pub const OP_APPROX_BLOCK: &str = "surface::surface_cache::p2::create_approximate_bezier_patch_block";

/// `slMaxTotalFacets` of `SubdivideByBlock`: largest number of split point pairs.
pub const MAX_TOTAL_FACETS: usize = 100_000;

// ---- GetNthBoundingPlane ------------------------------------------------------------

/// A boundary bounding plane ([`NthBoundingPlane::plane`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoundingPlane {
    /// `rsPlaneBasePointArg`: the plane's base point.
    pub base_point: Point3,
    /// `rsPlaneNormalArg`: the plane's normal (pointing off the surface).
    pub normal: Vec3,
    /// `pSamplePoint`: the boundary curve samples.
    pub sample_points: [Point3; PB_SAMPLE_COUNT],
    /// `rdToleranceArg`: the boundary curve's largest distance to the plane.
    pub tolerance: f64,
}

/// The output of [`PatchBoundaryBoundingPlanes::nth_bounding_plane`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NthBoundingPlane {
    /// `rbPlaneExistsArg`: the boundary is planar and the surface lies on one side of
    /// its plane.
    pub plane_exists: bool,
    /// `rbBoundaryDegenerateArg`: the boundary curve is degenerate.
    pub boundary_degenerate: bool,
    /// The plane outputs, written only when the plane exists.
    pub plane: Option<BoundingPlane>,
}

// ---- Bezier patch blocks ------------------------------------------------------------

/// The output of [`create_bezier_patch_block`].
#[derive(Debug, Clone)]
pub struct BezierPatchBlock {
    /// `rlNumUSpans`: non-zero u spans of the source.
    pub num_u_spans: usize,
    /// `rlNumVSpans`: non-zero v spans of the source.
    pub num_v_spans: usize,
    /// `rBeziers`: one Bezier patch per non-zero span pair, ordered
    /// `[patch00, patch01, .. patch0N, patch10, .. patchMN]`.
    pub beziers: Vec<NurbSurface>,
}

/// Decomposes the B-spline surface `source` into its Bezier patches, one for every
/// non-zero span pair (`sm_CreateBezierPatchBlock`).
///
/// # Errors
///
/// `SM_ERR` when the decomposition fails (upstream `GW_SER` of `sm_DecomposeSrf`: no
/// non-zero span, more breakpoints than spans); those of the knot vector reads.
pub fn create_bezier_patch_block(source: &NurbSurface) -> Result<BezierPatchBlock> {
    // get span counts
    let (p, q) = source.degrees();
    let (knu, knv) = source.knot_vectors()?;
    let num_u_spans = knu.span_count(p);
    let num_v_spans = knv.span_count(q);

    // store a bezier patch for every non-zero span
    // order: [patch00, patch01, ... patch0N, patch10, ... patchMN]
    let rows = decompose_srf(source).map_err(SolidError::nurbs_routine(OP_BEZ_BLOCK))?;
    let beziers: Vec<NurbSurface> = rows.into_iter().flatten().collect();
    if beziers.len() != num_u_spans * num_v_spans {
        return Err(invalid(OP_BEZ_BLOCK, "decomposition patch count mismatch"));
    }

    // all done
    Ok(BezierPatchBlock {
        num_u_spans,
        num_v_spans,
        beziers,
    })
}

/// The output of [`create_approximate_bezier_patch_block`].
#[derive(Debug, Clone)]
pub struct ApproximateBezierPatchBlock {
    /// `rlNumUSpans`: number of u spans (`u_splits.len() - 1`).
    pub num_u_spans: usize,
    /// `rlNumVSpans`: number of v spans (`v_splits.len() - 1`).
    pub num_v_spans: usize,
    /// `rUSplits`: the u split points.
    pub u_splits: Vec<f64>,
    /// `rVSplits`: the v split points.
    pub v_splits: Vec<f64>,
    /// `rBeziers`: one bicubic patch per span pair, ordered
    /// `[patch00, patch01, .. patch0N, patch10, .. patchMN]`.
    pub beziers: Vec<NurbSurface>,
}

/// Limits a knot list to 6 values: the ends and 4 equally spaced values between.
pub fn limit_splits(splits: &mut Vec<f64>) {
    if splits.len() > 6 {
        let (Some(&min), Some(&max)) = (splits.first(), splits.last()) else {
            return;
        };
        splits.truncate(6);
        let mut out = [0.0; 6];
        out[0] = min;
        out[5] = max;
        for (i, slot) in out.iter_mut().enumerate().take(5).skip(1) {
            let i = i as f64;
            *slot = min + (i / 5.0) * (max - min);
        }
        splits.clear();
        splits.extend_from_slice(&out);
    }
}

/// A zero-filled bicubic patch (`sm_InitNurbSurfaceMemory(pSurface, 3, 3, 3, 3, 7,
/// 7)` on calloc'ed block memory).
pub fn bicubic_block_patch() -> Result<NurbSurface> {
    crate::nurbs::nurbs_srf::allocate_nurb_surface(3, 3, 3, 3, 7, 7)
}

// ---- the cache ------------------------------------------------------------------------

/// The output of [`SurfaceCache::test_against_tolerances`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ToleranceTest {
    /// `rbNeedsSubdivision`: the patch fails some tessellation test.
    pub needs_subdivision: bool,
    /// `reSubdivisionDirection`: suggested split direction ([`SurfParamType::U`]:
    /// child 1 left, child 2 right; [`SurfParamType::V`]: child 1 bottom, child 2 top).
    pub direction: SurfParamType,
}

/// Turns an [`SolidError::Unported`] or any other error of an ignored status into
/// "ignored": `Ok(None)` for ignored failures, the error for `Unported`.
pub fn ignore<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// The chord height outputs of `sm_ComputeNetConstants` (U, V and diagonal).
pub const CHORD_HEIGHTS: ConstantsRequest = ConstantsRequest {
    u_chord_height: true,
    v_chord_height: true,
    u_angle_deg: false,
    v_angle_deg: false,
    uv_chord_height: true,
};

/// The turning angle outputs of `sm_ComputeNetConstants` (U and V).
pub const ANGLES: ConstantsRequest = ConstantsRequest {
    u_chord_height: false,
    v_chord_height: false,
    u_angle_deg: true,
    v_angle_deg: true,
    uv_chord_height: false,
};

/// An all-zero box (zero-filled `SmMemBlockMgr` memory).
pub const fn zero_box() -> Extent3d {
    Extent3d::from_bounds(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
}
