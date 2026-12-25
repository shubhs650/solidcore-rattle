// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::setback_station` has in this crate, besides all that the crates below have under this name.


use super::station::vec3;
use super::station::STATION_STEP;
use crate::error::Result;
use crate::geom::krawczyk::{inverse_of_columns2, NEWTON_STEPS};
use crate::math::det;
use crate::math::{Point2, Point3, Vec3};

/// The edge at one station: its point `C(s)` and its first and second derivatives in its own
/// parameter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeJet {
    /// `C(s)`.
    pub point: Point3,
    /// `C′(s)`.
    pub d1: Vec3,
    /// `C″(s)`.
    pub d2: Vec3,
}

/// A foot of a setback chamfer on its support: its parameters, its point, and how it moves
/// as the setback grows.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SetbackFoot {
    /// The foot's (u, v) on the support.
    pub uv: Point2,
    /// The foot `S(u, v)`.
    pub point: Point3,
    /// `∂S/∂d`: the foot's motion per unit of setback at this station (the implicit function
    /// theorem on the foot's system).
    pub along: Vec3,
}

/// The feet of a chord at one station, and the equal setback that puts them `chord` apart.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChordFeet {
    /// The equal setback.
    pub d: f64,
    /// The feet on supports 1 and 2.
    pub feet: [SetbackFoot; 2],
}

/// `m x` for a 2 × 2 matrix by rows.
pub fn times(m: &[[f64; 2]; 2], x: [f64; 2]) -> [f64; 2] {
    [
        m[0][0] * x[0] + m[0][1] * x[1],
        m[1][0] * x[0] + m[1][1] * x[1],
    ]
}
