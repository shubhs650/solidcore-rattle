// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_section::certificate::{curve_derivs_over, NurbsCurve};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::native_affine::LineDefinition;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::math::Vec3;
use crate::nurbs::math::{NOW, NOZ};

pub const OP: &str = "curve::curve::projected_pair";
// A work budget, not a derived bound: exhausting it refuses, it never returns
// an uncertified pair.
pub const MAX_BOXES: usize = 32_768;
// Two varying parameters can alternate splits. 128 allows more than 53 binary
// refinements per coordinate before refusing, while MAX_BOXES bounds total work.
// At representational adjacency the explicit no-subdivision check still refuses.
pub const MAX_DEPTH: usize = 128;
// The Taylor helper forms factorials in f64: through 18! they are exact integers.
pub const MAX_DEGREE: usize = 18;

pub fn refused(reason: &'static str) -> SolidError {
    SolidError::Unsupported {
        operation: OP,
        reason,
    }
}

#[derive(Clone, Copy)]
pub struct Piece {
    pub range: Ivl,
    pub knot: Option<usize>,
}

pub fn vector([x, y, z]: [Ivl; 3]) -> V3<Ivl> {
    V3 { x, y, z }
}

pub fn add(a: V3<Ivl>, b: V3<Ivl>) -> V3<Ivl> {
    V3 {
        x: a.x + b.x,
        y: a.y + b.y,
        z: a.z + b.z,
    }
}

pub fn sub(a: V3<Ivl>, b: V3<Ivl>) -> V3<Ivl> {
    V3 {
        x: a.x - b.x,
        y: a.y - b.y,
        z: a.z - b.z,
    }
}

pub fn scale(a: V3<Ivl>, b: Ivl) -> V3<Ivl> {
    V3 {
        x: a.x * b,
        y: a.y * b,
        z: a.z * b,
    }
}

fn cross(a: V3<Ivl>, b: V3<Ivl>) -> V3<Ivl> {
    V3 {
        x: a.y * b.z - a.z * b.y,
        y: a.z * b.x - a.x * b.z,
        z: a.x * b.y - a.y * b.x,
    }
}

/// Apply the unnormalized double-cross projection; scaling the normal by
/// `a` scales the resulting vector by `a*a`.
pub fn project(v: V3<Ivl>, normal: V3<Ivl>) -> V3<Ivl> {
    cross(cross(normal, v), normal)
}

pub fn dot(a: V3<Ivl>, b: V3<Ivl>) -> Ivl {
    (a.x * b.x + a.y * b.y) + a.z * b.z
}

pub fn square(x: Ivl) -> Ivl {
    Ivl::checked(x.mig() * x.mig(), x.mag() * x.mag())
}

pub fn norm_squared(v: V3<Ivl>) -> Ivl {
    (square(v.x) + square(v.y)) + square(v.z)
}

#[derive(Clone, Copy)]
pub struct Cell {
    pub a: Piece,
    pub b: Piece,
    pub depth: usize,
}

#[derive(Clone, Copy)]
pub struct Candidate {
    pub parameters: [f64; 2],
    pub reported: f64,
    pub lower: f64,
    pub upper: f64,
}
