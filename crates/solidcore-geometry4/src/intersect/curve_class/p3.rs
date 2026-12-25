// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p3` has in this crate, besides all that the crates below have under this name.


use crate::error::{ignore_status, EntityRef, Result, SolidError};
use crate::geom::certified::{next_down, next_up};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::are_parallel;
use crate::geom::tol::are_same;
use crate::geom::tol::are_same_to_tol;
use crate::geom::tol::eff_zero_param;
use crate::geom::tol::eff_zero_sq;
use crate::geom::tol::is_zero_to_tol;
use crate::geom::tol::scaled_zero_sqrt_of;
use crate::geom::tol::ScaledZero;
use crate::intersect::curve_class::p1::IntervalPosition;
use crate::intersect::curve_class::p7::CoincidentMaybe;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::PointClassType;
use crate::intersect::point_class::Precedence;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::math::gamma;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::topology::{edge as topo_edge, vertex as topo_vertex, VertexId};

pub const OP_FIND: &str = "intersect::curve_class::p3::CurveClassification::find_interval";
pub const OP_FIND_PC: &str = "intersect::curve_class::p3::CurveClassification::find_point_class";
pub const OP_INSERT: &str = "intersect::curve_class::p3::CurveClassification::insert_point_class";
pub const OP_REMOVE: &str = "intersect::curve_class::p3::CurveClassification::remove_point_class";
pub const OP_NEAR_VERTEX: &str = "intersect::curve_class::p3::change_edge_point_class_to_near_vertex";

use super::p1::{missing_defect, EDGE_NO_VERTEX, PC_NO_OBJECT};
use crate::error::intersect::IntersectFailure;

/// The index `FindInterval` leaves in `rlIndex` until it finds an interval.
pub const NO_INTERVAL: usize = 999_999;

/// The outputs of [`CurveClassification::find_interval`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FoundInterval {
    /// `rlIndex`: the containing interval ([`NO_INTERVAL`] when none was found).
    pub index: usize,
    /// `rdEndDist3d`: for start and end positions, the distance along the curve to the
    /// interval end point (0 when the parameter is within tolerance of the boundary
    /// parameter).
    pub end_dist_3d: f64,
    /// `rePosition`: start, inside, end, or outside (the error value).
    pub position: IntervalPosition,
}

/// Which point classification of which interval a pointer from `GetPointClassByIndex`
/// would address.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PointClassLoc {
    /// The interval.
    pub interval: usize,
    /// [`IntervalPosition::Start`], `Inside` (the interior) or `End`.
    pub end: IntervalPosition,
}

/// `SM_FALSE` / `SM_TRUE` / `UNSURE`, the tri-state `AreCoincidentMaybe` returns.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Coincident {
    /// `FALSE`.
    No,
    /// `TRUE`.
    Yes,
    /// `UNSURE`.
    Unsure,
}

// ---- helpers ------------------------------------------------------------------------------

pub fn unresolved(op: &'static str) -> SolidError {
    SolidError::invalid_input(op, "classification object handle does not resolve")
}

/// A piece of a curve enclosed about its chord `[a, b]`: every point of the piece within
/// `rho` of that segment and every point of the segment within `rho` of the piece, `a` and
/// `b` within `ea` and `eb` of the piece's exact ends ([`piece_tube`]).
#[derive(Clone, Copy)]
pub struct Tube {
    pub a: Point3,
    pub ea: f64,
    pub b: Point3,
    pub eb: f64,
    pub rho: f64,
}

impl Tube {
    /// The same tube with its ends swapped.
    pub const fn reversed(self) -> Self {
        Self {
            a: self.b,
            ea: self.eb,
            b: self.a,
            eb: self.ea,
            rho: self.rho,
        }
    }
}

/// Pieces of a curve on a surface's chord gap ([`crv_on_surf_tube`]) bisects before it
/// refuses.
pub const CRV_ON_SURF_TUBE_PIECES: usize = 256;

/// An upper bound of the distance from `q` to the segment `[a, b]`: the distance to its
/// point at the clamped projection fraction `s` (any `s` in `[0, 1]` bounds it), widened by
/// the rounding of that point and of the difference and norm (`γ_16` of the largest
/// coordinate, `γ_4` relative). NaN for a NaN coordinate.
pub fn segment_distance_bound(q: Point3, a: Point3, b: Point3) -> f64 {
    let ab = b - a;
    let len2 = ab.dot(ab);
    let s = if len2 > 0.0 {
        let s = (q - a).dot(ab) / len2;
        if s.is_finite() {
            s.clamp(0.0, 1.0)
        } else {
            0.0
        }
    } else {
        0.0
    };
    let size = |v: Point3| v.x.abs().max(v.y.abs()).max(v.z.abs());
    let scale = size(q).max(size(a)).max(size(b));
    ((q - (a + s * ab)).length() + gamma(16) * scale) * (1.0 + gamma(4))
}

/// The part of the classified interval within which a curve must leave the band of an edge
/// for its contact with the edge to be a tangent touch ([`snap_tangent_touch_to_end`]):
/// upstream's `size_ratio` bound for a run it takes for a tangent touch (`sm_InsertSolutions`).
pub const TOUCH_SIZE_RATIO: f64 = 0.05;

/// The least distance from the edge, as a part of its angle to the edge times its way to the
/// curve's end, of a point solution [`snap_tangent_touch_to_end`] takes for a point of a
/// tangent touch: a quarter of a parabola's (one half), where a crossing's is zero.
pub const TOUCH_GAP_RATIO: f64 = 0.125;
