// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::face::p2::*;
pub(crate) use ::solidcore_geometry3::topology::face::p2::*;

use crate::error::topology::TopologyFailure;
use crate::error::{
    EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER, SM_FALSE, SM_TRUE,
};
use crate::geom::a_object;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::geom::tol::are_same;
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Rng;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::query::face::p3 as qf3;
use crate::surface::offset_surface::SS_UNKNOWN;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::topology as topo;
use crate::topology::vertexuse as vu1;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::FaceuseId;
use crate::topology::LoopId;
use crate::topology::LoopuseId;
use crate::topology::LoopuseStart;
use crate::topology::RegionId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;

pub const OP: &str = "topology::face::p2";

/// `UNSURE`: the "not yet known" value of an `SmBoolean` such as
/// [`crate::topology::Face::rectangular_trim`].
pub(crate) use crate::error::SM_UNSURE as UNSURE;

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// Ignores a status upstream ignores, keeping [`SolidError::Unported`].
pub fn ignored<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

// ---- static helpers of loop orientation ---------------------------------------------------

/// `sm_CheckSeamCrossing`: when the step from `uv1` to `uv2` jumps more than 90% of a
/// closed direction's period of `domain`, moves `uv1` into `uv2`'s period and adds the
/// period (with the sign of the jump's opposite) to `param_shift`. Returns whether a
/// seam was crossed: `false` for a surface closed in neither direction (upstream
/// returns `SM_SUCCESS` there, `true` as an `SmBoolean`; WR-87).
pub fn check_seam_crossing(
    uv1: &mut Point2,
    uv2: Point2,
    domain: &Extent2d,
    closed_u: bool,
    closed_v: bool,
    param_shift: &mut Vec2,
) -> bool {
    let mut ret = false;

    if !closed_u && !closed_v {
        // nothing can be crossed (upstream returns SM_SUCCESS as an SmBoolean, WR-87)
        return false;
    }

    if closed_u {
        let ivl = domain.u_interval();
        let period = ivl.length();
        let jump = uv2.x - uv1.x;

        // The caller is stepping along the curve in 0.05 increments.
        if jump.abs() > 0.90 * period {
            if uv2.x < uv1.x {
                // Jumped from high end to low.
                param_shift.x += period;
                uv1.x -= period; // Bring prev pt into same period as curr pt.
            } else {
                // Jumped from low end to high.
                param_shift.x -= period;
                uv1.x += period;
            }
            ret = true;
        }
    }

    if closed_v {
        let ivl = domain.v_interval();
        let period = ivl.length();
        let jump = uv2.y - uv1.y;

        // The caller is stepping along the curve in 0.05 increments.
        if jump.abs() > 0.90 * period {
            if uv2.y < uv1.y {
                // Jumped from high end to low.
                param_shift.y += period;
                uv1.y -= period;
            } else {
                // Jumped from low end to high.
                param_shift.y -= period;
                uv1.y += period;
            }
            ret = true;
        }
    }

    ret
}

/// The result of [`are_connected`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Connection {
    /// The end of the first edge use meets the start of the second.
    pub connected: bool,
    /// `pOptOnSingularity`: both ends lie on a singularity (with a gap above the UV
    /// tolerance).
    pub on_singularity: bool,
    /// `pOptCrossesMissingSeam`: the gap spans a missing seam.
    pub crosses_missing_seam: bool,
}

/// Not upstream (#14257): how far along a UV trim's control polygon an end move reaches,
/// in gaps ([`spread_end_move`]). It is the ratio `sm_FixUVTrimCurves` already calls
/// small: a gap above a twentieth of the face's UV domain is left alone.
pub const END_MOVE_REACH: f64 = 20.0;

/// The most pieces [`keep_trim_covered`]'s bounds bisect a trim into: the bisection's 32 first
/// pieces cut once more (about 70 µs a piece on a dense loft net).
pub const KEEP_COVERED_PIECES: usize = 64;
