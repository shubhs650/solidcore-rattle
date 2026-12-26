// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve_cache` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::curve::curve_cache::*;

use crate::curve::curve::knots_ignoring_status;
use crate::curve::curve::p2::at;
use crate::error::curve::CurveFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d};
use crate::geom::object;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol::is_zero;
use crate::geom::tol::SmallTopoType;
use crate::geom::tree::{
    AuxDataType, CurveSpanRef, NodeData, NodeGeomType, NodeId, Tree, TreeNode, TreeOwner,
};
use crate::geom::vector3d::{acos, sqrt, Point3, Vec3};
use crate::math::{max2, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest};
use crate::nurbs::crv_basic::Curve as Nurb;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::nurbs_crv::{
    copy_nurb_curve, create_bez_segments, crv_split, crv_trim, to_euclid,
};

/// `SmCurveCache_TYPE` (`CURV_BASE_TYPE + 100`).
pub const TYPE: i64 = 14100;

/// `SmCurveCache::GetTypeString`.
pub const TYPE_STRING: &str = "SmCurveCache_TYPE";

/// `SM_CONTINUITY_ANGLE` (`SM_ANG_TOL_DEG`, degrees).
pub const CONTINUITY_ANGLE: f64 = 0.5;

pub const OP_TESS: &str = "curve::curve_cache::CurveCache::tessellate";
pub const OP_TREE: &str = "curve::curve_cache::CurveCache::build_tree";
pub const OP_CONST: &str = "curve::curve_cache::compute_constants";
pub const OP_BLOCK: &str = "curve::curve_cache::create_bezier_segment_block";
pub const OP_BUILD: &str = "curve::curve_cache::build_bezier_spans";
pub const OP_SPLIT: &str = "curve::curve_cache::split_segment";
pub const OP_SPAN: &str = "curve::curve_cache::CurveCache::span";

/// Most split halves one [`CurveCache::tessellate`] examines (not upstream; see the
/// module deviations): `2^16`, 16 times the most any upstream fixture or committed
/// difftest case examines (4,024).
pub const MAX_TESS_SPLITS: u64 = 1 << 16;
pub const OP_PARENT: &str = "curve::curve_cache::CurveCache::parent";

/// True for `SmCurveCache_TYPE` and its base `SmObject_TYPE`
/// (`SmCurveCache::IsKindOf`).
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    t == TYPE || object::is_kind_of(t)
}

pub fn invalid(operation: &'static str, reason: &'static str) -> SolidError {
    SolidError::InvalidInput { operation, reason }
}

// ---- the cache ------------------------------------------------------------------

/// The tessellation controls of a [`CurveCache`] (the constructor arguments of
/// `SmCurveCache`); a zero tolerance is ignored.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveCacheOptions {
    /// `bMakeFullTree`: keep every node; else parents passing all tests become
    /// leaves (only with `compute_aux_tree_data`).
    pub make_full_tree: bool,
    /// `dChordHeightTolerance`: largest leaf polygon vertex to base line distance.
    pub chord_height_tolerance: f64,
    /// `dAngleTolDeg`: largest leaf polygon vertex angle sum, degrees.
    pub angle_tol_deg: f64,
    /// `dOffAxisTolerance`: largest second dimension of a leaf polygon box.
    pub off_axis_tolerance: f64,
    /// `lMinimumNumberOfSegments`: limits the largest leaf interval.
    pub min_segments: u64,
    /// `bComputeAuxTreeData`: propagate child properties up to parent nodes.
    pub compute_aux_tree_data: bool,
    /// `dMax3DDistance`: largest leaf polygon base line length.
    pub max_3d_distance: f64,
    /// `dMinimumParametricRatio`: smallest leaf interval / curve interval.
    pub min_parametric_ratio: f64,
}

impl Default for CurveCacheOptions {
    /// Upstream's default arguments (only `dMinimumParametricRatio` is non-zero,
    /// `0.0001`).
    fn default() -> Self {
        Self {
            make_full_tree: false,
            chord_height_tolerance: 0.0,
            angle_tol_deg: 0.0,
            off_axis_tolerance: 0.0,
            min_segments: 0,
            compute_aux_tree_data: false,
            max_3d_distance: 0.0,
            min_parametric_ratio: 0.0001,
        }
    }
}

/// Outputs of [`compute_constants`] (`sm_ComputeConstants`). When a tolerance is
/// exceeded the computation stops and only the value tested against it is set.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SpanConstants {
    /// `rdMaxLength`: control polygon base line length.
    pub max_length: f64,
    /// `rdMaxChordHeightSquared`: largest squared vertex to base line distance.
    pub max_chord_height_squared: f64,
    /// `rdMaxTurningAngleDeg`: sum of the polygon vertex angles, degrees.
    pub max_turning_angle_deg: f64,
    /// `rdOffAxisDistance`: second largest polygon box size when the off-axis test
    /// failed.
    pub off_axis_distance: f64,
    /// `rdCurveDistance`: Bezier / curve distance when above the approximation
    /// tolerance.
    pub curve_distance: f64,
    /// `rbNullCurve`: every polygon vertex coincides with the first.
    pub null_curve: bool,
}

/// The curve data a node points at.
pub fn curve_ref<O: Copy + PartialEq>(tree: &Tree<O>, id: NodeId) -> Result<CurveSpanRef> {
    match tree.node(id)?.data {
        NodeData::Curve(r) => Ok(r),
        NodeData::None | NodeData::ObjectList(_) | NodeData::Surface(_) => {
            Err(invalid(OP_TREE, "child node has no curve data"))
        }
    }
}

// ---- file-static helpers ----------------------------------------------------------

/// The control polygon of the leaf Beziers `left..=right` without the shared end
/// vertices (`sm_GetBezierPolygon`).
///
/// # Errors
///
/// `InvalidInput` for spans or control points out of range.
pub fn bezier_polygon(leaf_beziers: &[Nurb], left: usize, right: usize) -> Result<Vec<Point3>> {
    const OP: &str = "curve::curve_cache::bezier_polygon";
    let first = leaf_beziers
        .get(left)
        .ok_or_else(|| invalid(OP, "span index out of range"))?;
    let mut polygon = Vec::new();

    // init with the 1st control point of the 1st span
    let cp0 = first
        .cpts()
        .first()
        .ok_or_else(|| invalid(OP, "empty control polygon"))?;
    polygon.push(to_euclid(*cp0));

    // add non-overlapping control-polygon vertices for the rest of the spans
    for i in left..=right {
        let bez = leaf_beziers
            .get(i)
            .ok_or_else(|| invalid(OP, "span index out of range"))?;
        for j in 1..=bez.degree() {
            let cp = bez
                .cpts()
                .get(j)
                .ok_or_else(|| invalid(OP, "control point index out of range"))?;
            polygon.push(to_euclid(*cp));
        }
    }
    Ok(polygon)
}

/// The average of two control points, missing `z` / `w` staying missing.
pub fn cpt_mid(a: CPoint, b: CPoint) -> CPoint {
    // Careful: do not add NL_NOZ or NL_NOW values together.
    CPoint::new(
        (a.x + b.x) / 2.0,
        (a.y + b.y) / 2.0,
        if a.z == NOZ { NOZ } else { (a.z + b.z) / 2.0 },
        if a.w == NOW { NOW } else { (a.w + b.w) / 2.0 },
    )
}
