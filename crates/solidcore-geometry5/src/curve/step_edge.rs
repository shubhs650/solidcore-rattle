// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::step_edge` has in this crate, besides all that the crates below have under this name.


use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::math::Point3;

pub const OP: &str = "curve::step_edge::edge_interval";

/// The vertices bounding an `EDGE_CURVE`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum EdgeVertices {
    /// One vertex is both the start and the end (`edge_start` and `edge_end` are the
    /// same entity): the edge is the whole of a closed curve.
    Single(Point3),
    /// Two vertices (two entities, even when they lie at one point).
    Pair {
        /// The `edge_start` vertex's point.
        start: Point3,
        /// The `edge_end` vertex's point.
        end: Point3,
    },
}

/// An edge's parameters on its curve, in the curve's STEP parameter space.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepEdgeInterval {
    /// The STEP parameter of the edge's start vertex.
    pub start: f64,
    /// The STEP parameter of the edge's end vertex.
    pub end: f64,
    /// The edge runs along the curve's parameter (`start < end`).
    pub with_curve: bool,
    /// On an open curve, `same_sense` disagrees with the order of the vertices'
    /// parameters (the order decides; see [`edge_interval`]). Always `false` on a
    /// closed curve, where `same_sense` decides.
    pub sense_mismatch: bool,
    /// The distance from the start vertex to the curve's point at [`Self::start`].
    pub start_gap: f64,
    /// The distance from the end vertex to the curve's point at [`Self::end`].
    pub end_gap: f64,
}

impl StepEdgeInterval {
    /// The interval from the smaller parameter to the larger.
    #[must_use]
    pub fn interval(&self) -> Extent1d {
        Extent1d::from_min_max(self.start.min(self.end), self.start.max(self.end))
    }
}

/// The STEP period of circles and ellipses, in degrees.
pub const PERIOD: f64 = 360.0;

/// How an edge's parameters lie on its curve.
pub enum Shape {
    /// A circle or an ellipse: periodic in its STEP angle.
    Periodic,
    /// Every point has one parameter.
    Open,
    /// The ends coincide: the seam point has two parameters, the curve's ends.
    Closed,
}

pub fn is_finite(p: Point3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

/// A finite parameter, or [`SolidError::InvalidInput`].
pub fn finite(t: f64) -> Result<f64> {
    if t.is_finite() {
        Ok(t)
    } else {
        Err(SolidError::invalid_input(
            OP,
            "no finite parameter for a vertex",
        ))
    }
}

/// The length from `from` up to `to` along the period, in `(0, PERIOD]` (equal
/// angles are a full turn).
pub fn turn(from: f64, to: f64) -> f64 {
    let d = (to - from).rem_euclid(PERIOD);
    if d > 0.0 && d < PERIOD {
        d
    } else {
        PERIOD
    }
}
