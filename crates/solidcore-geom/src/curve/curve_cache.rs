// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve_cache` has in this crate, besides all that the crates below have under this name.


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
use crate::nurbs::math::NOW;
use crate::nurbs::math::NOZ;

// ---- span data ------------------------------------------------------------------

/// The data of one node of a curve decomposition (`SmBezierAux1d`): for a leaf
/// the properties of its Bezier span, for a parent those propagated up from its
/// children.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BezierAux1d {
    /// `m_lLeft`: index of the leftmost leaf span below (a leaf's own index).
    pub left: u64,
    /// `m_lRight`: index of the rightmost leaf span below (a leaf's own index).
    pub right: u64,
    /// `m_aeConts`: continuity to the left and right decomposition neighbours.
    pub conts: [ContinuityType; 2],
    /// `m_dMaxLength`: control polygon base line length (parents: the sum).
    pub max_length: f64,
    /// `m_dMaxChordHeightSquared`: largest squared polygon vertex to base line
    /// distance.
    pub max_chord_height_squared: f64,
    /// `m_dMaxTurningAngleDeg`: accumulated polygon vertex angle, degrees.
    pub max_turning_angle_deg: f64,
    /// `m_sIvl`: parameter interval of the span.
    pub interval: Extent1d,
    /// Start and end point of the span (`GetEnds`), stored when the tree is built
    /// (see the module deviations); `UNDEF` before.
    pub ends: [Point3; 2],
}

impl Default for BezierAux1d {
    /// Zero-filled block memory (`SmMemBlockMgr`).
    fn default() -> Self {
        Self {
            left: 0,
            right: 0,
            conts: [ContinuityType::Undefined; 2],
            max_length: 0.0,
            max_chord_height_squared: 0.0,
            max_turning_angle_deg: 0.0,
            interval: Extent1d::from_raw(0.0, 0.0),
            ends: [Vec3::UNDEF; 2],
        }
    }
}

impl BezierAux1d {
    /// The span's parameter interval (`GetInterval`).
    #[must_use]
    pub const fn interval(&self) -> &Extent1d {
        &self.interval
    }
}

/// A leaf of a curve decomposition (`SmBezierSpan`): its [`BezierAux1d`] data and
/// a tight box.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BezierSpan {
    /// The `SmBezierAux1d` base.
    pub aux: BezierAux1d,
    /// `m_sPseudoBox`: tight (parallelepiped) box of the span, set by
    /// [`CurveCache::build_tree`].
    pub pseudo_box: PseudoBox,
}

impl BezierSpan {
    /// The span's pseudo box (`GetPseudoBox`).
    #[must_use]
    pub const fn pseudo_box(&self) -> &PseudoBox {
        &self.pseudo_box
    }

    /// The span's parameter interval (`GetInterval`).
    #[must_use]
    pub const fn interval(&self) -> &Extent1d {
        &self.aux.interval
    }
}
