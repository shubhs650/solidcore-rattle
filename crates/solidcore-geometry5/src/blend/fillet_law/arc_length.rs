// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_law::arc_length` has in this crate, besides all that the crates below have under this name.


use super::{FilletLaw, FilletLawKind};
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::Point3;
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::{Result, Vec3};

/// The 8-point Gauss-Legendre abscissae on `[-1, 1]` (positive half).
pub const GL_X: [f64; 4] = [
    0.183_434_642_495_649_8,
    0.525_532_409_916_329,
    0.796_666_477_413_626_7,
    0.960_289_856_497_536_3,
];
/// The weights of [`GL_X`].
pub const GL_W: [f64; 4] = [
    0.362_683_783_378_362,
    0.313_706_645_877_887_3,
    0.222_381_034_453_374_5,
    0.101_228_536_290_376_3,
];

/// Nodes per knot span of the curve.
pub const PIECES_PER_SPAN: usize = 32;

/// Nodes over the edge for a curve with no knots of its own.
pub const PIECES_NO_KNOTS: usize = 32;

/// Relative spread of the speed below which a curve is taken as parametrised in proportion
/// to its arc length.
pub const CONSTANT_SPEED: f64 = 1.0e-12;

/// One node of the table: the curve parameter, the arc length from the table's start and
/// its first two derivatives by the parameter, from the left and from the right (they differ
/// at a knot where the curve is only C1 or C0).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Node {
    pub t: f64,
    pub s: f64,
    pub left: Slopes,
    pub right: Slopes,
}

/// `s'` and `s''` on one side of a node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Slopes {
    pub ds: f64,
    pub dds: f64,
}

/// How many times a piece of [`FilletLaw::along_arc_length`]'s law may be halved.
const MAX_HALVINGS: u32 = 10;

/// The share of the radius a piece of [`FilletLaw::along_arc_length`]'s law is held to.
const LAW_FIT: f64 = 1.0e-12;

/// The law between `start` and `end` (value `s` and slopes by the share): its quintic
/// Hermite's Bezier points pushed to `pieces` and `end`'s share to `knots`, or the piece
/// halved where the quintic is more than [`LAW_FIT`] of the radius off the law inside it;
/// `false` (nothing to push for the law) where a piece is still off after [`MAX_HALVINGS`].
pub fn fit_piece(
    at: &mut dyn FnMut(f64, bool) -> Result<Node>,
    start: Node,
    end: Node,
    halvings: u32,
    pieces: &mut Vec<[f64; 6]>,
    knots: &mut Vec<f64>,
) -> Result<bool> {
    let h = end.t - start.t;
    let tol = LAW_FIT * (1.0 + start.s.abs() + end.s.abs());
    let mut worst: f64 = 0.0;
    for x in [0.25, 0.5, 0.75] {
        let share = start.t + x * h;
        let (fitted, _, _) = hermite(start, end, share);
        worst = worst.max((fitted - at(share, false)?.s).abs());
    }
    // (a NaN is not within it either)
    if worst.is_nan() || worst > tol {
        if halvings >= MAX_HALVINGS {
            // not held after the last halving: no law is made
            return Ok(false);
        }
        let mid = start.t + 0.5 * h;
        let (left, right) = (at(mid, true)?, at(mid, false)?);
        if !fit_piece(at, start, left, halvings + 1, pieces, knots)? {
            return Ok(false);
        }
        return fit_piece(at, right, end, halvings + 1, pieces, knots);
    }
    let (p0, m0, a0) = (start.s, start.right.ds * h, start.right.dds * h * h);
    let (p1, m1, a1) = (end.s, end.left.ds * h, end.left.dds * h * h);
    pieces.push([
        p0,
        p0 + m0 / 5.0,
        p0 + 2.0 * m0 / 5.0 + a0 / 20.0,
        p1 - 2.0 * m1 / 5.0 + a1 / 20.0,
        p1 - m1 / 5.0,
        p1,
    ]);
    knots.push(end.t);
    Ok(true)
}

/// How many times [`refine`] may halve a piece of the table.
pub const MAX_REFINE: u32 = 12;

/// The share of the arc length a piece of the table is held to ([`refine`]).
pub const TABLE_FIT: f64 = 1.0e-12;

/// The quintic Hermite interpolant of `s` between two nodes, and its first two
/// derivatives, at `t`.
pub fn hermite(n0: Node, n1: Node, t: f64) -> (f64, f64, f64) {
    let h = n1.t - n0.t;
    let x = (t - n0.t) / h;
    let (x2, x3) = (x * x, x * x * x);
    let (x4, x5) = (x3 * x, x3 * x2);
    let (p0, m0, a0) = (n0.s, n0.right.ds * h, n0.right.dds * h * h);
    let (p1, m1, a1) = (n1.s, n1.left.ds * h, n1.left.dds * h * h);
    // the basis: value, slope and curvature at 0, then at 1
    let b = [
        1.0 - 10.0 * x3 + 15.0 * x4 - 6.0 * x5,
        x - 6.0 * x3 + 8.0 * x4 - 3.0 * x5,
        0.5 * (x2 - 3.0 * x3 + 3.0 * x4 - x5),
        10.0 * x3 - 15.0 * x4 + 6.0 * x5,
        -4.0 * x3 + 7.0 * x4 - 3.0 * x5,
        0.5 * (x3 - 2.0 * x4 + x5),
    ];
    let d = [
        -30.0 * x2 + 60.0 * x3 - 30.0 * x4,
        1.0 - 18.0 * x2 + 32.0 * x3 - 15.0 * x4,
        0.5 * (2.0 * x - 9.0 * x2 + 12.0 * x3 - 5.0 * x4),
        30.0 * x2 - 60.0 * x3 + 30.0 * x4,
        -12.0 * x2 + 28.0 * x3 - 15.0 * x4,
        0.5 * (3.0 * x2 - 8.0 * x3 + 5.0 * x4),
    ];
    let dd = [
        -60.0 * x + 180.0 * x2 - 120.0 * x3,
        -36.0 * x + 96.0 * x2 - 60.0 * x3,
        0.5 * (2.0 - 18.0 * x + 36.0 * x2 - 20.0 * x3),
        60.0 * x - 180.0 * x2 + 120.0 * x3,
        -24.0 * x + 84.0 * x2 - 60.0 * x3,
        0.5 * (6.0 * x - 24.0 * x2 + 20.0 * x3),
    ];
    let c = [p0, m0, a0, p1, m1, a1];
    let dot = |w: &[f64; 6]| w.iter().zip(c).map(|(w, c)| w * c).sum::<f64>();
    (dot(&b), dot(&d) / h, dot(&dd) / (h * h))
}
