// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::normal_cone` has in this crate, besides all that the crates below have under this name.


use crate::error::Result;
use crate::geom::certified::above;
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::Vec3;
use crate::math::det;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::math::gamma;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::srf_basic::Surface as NlSurface;
use crate::surface::ball_patch::{BallPatch, ON_SPHERE_REL_TOL};

pub const OP: &str = "surface::normal_cone::intersection_reach";

/// How many radii, each four times the last, [`intersection_reach`] tries.
pub const REACH_WINDOWS: usize = 8;

/// The most pieces [`intersection_reach`] reads for one radius.
pub const MAX_PIECES: usize = 4096;

/// The two cones' half angles together (radians) below which a piece is not halved
/// further: the angle read is then within this of the least angle over the piece.
pub const FINE: f64 = 0.02;

/// The most curve pieces the normal cone of a linear sweep reads (module docs).
pub const EXTRUSION_PIECES: usize = 256;

/// The most generator pieces the normal cone of a surface of revolution reads (module
/// docs).
pub const REVOLUTION_PIECES: usize = 256;

/// How many times a surface in its STEP parameterisation is unwrapped.
pub const STEP_DEPTH: usize = 8;

/// A cone that holds the normal line of a surface at every point of it inside a ball.
#[derive(Clone, Copy, Debug)]
pub struct NormalCone {
    /// The cone's unit axis (either sense: the normals are lines).
    pub axis: Vec3,
    /// Its half angle in radians, rounding included; below a quarter turn.
    pub half_angle: f64,
}

impl NormalCone {
    /// A proved interval `[lo, hi]` (radians, within `0..=pi`) of the angle between the unit
    /// `d` and every normal in the nappe of the cone that holds `toward`, a normal of the same
    /// field at a point inside the ball (module docs); `None` where `toward` decides no nappe
    /// (square to the axis, or not finite).
    pub fn angle_interval(&self, toward: Vec3, d: Vec3) -> Option<[f64; 2]> {
        let sense = self.axis.dot(toward);
        if !above(sense.abs(), 0.0) {
            return None;
        }
        let a = if sense < 0.0 {
            self.axis * -1.0
        } else {
            self.axis
        };
        let theta = det::atan2(a.cross(d).length(), a.dot(d));
        if !theta.is_finite() {
            return None;
        }
        let pi = std::f64::consts::PI;
        let lo = theta * (1.0 - gamma(8)) - gamma(8) - self.half_angle;
        let hi = theta * (1.0 + gamma(8)) + gamma(8) + self.half_angle;
        Some([lo.max(0.0), hi.min(pi)])
    }
}

/// The angle within which every point of a ball of radius `rho` is seen from a point at
/// the distance `len` (read to `e`) of its centre, rounding included; `None` where the
/// ball reaches that point or a number is not finite.
pub fn seen_within(rho: f64, len: f64, e: f64) -> Option<f64> {
    let (num, den) = (rho + 2.0 * e, len - e);
    if !(num.is_finite() && den.is_finite() && num >= 0.0 && den > 0.0 && num < den) {
        return None;
    }
    let half = det::asin(num / den) * (1.0 + gamma(8)) + gamma(8);
    (half.is_finite() && half < 0.5 * std::f64::consts::PI).then_some(half)
}

/// The cone about `axis` (not yet unit) of the half angle `half_angle`; `None` for an
/// axis of no length.
pub fn cone_about(axis: Vec3, half_angle: f64) -> Option<NormalCone> {
    let len = axis.length();
    (len.is_finite() && len > 0.0).then(|| NormalCone {
        axis: axis / len,
        half_angle,
    })
}

/// The cone of a sphere about `c` over the ball of `radius` about `centre` (module docs).
pub fn sphere_cone(c: Vec3, centre: Vec3, radius: f64) -> Option<NormalCone> {
    let v = centre - c;
    let e = gamma(16) * (centre.length() + c.length());
    cone_about(v, seen_within(radius, v.length(), e)?)
}

/// The angle between `a` and `b` as lines, by `atan2` of the cross and the dot products.
pub fn line_angle(a: Vec3, b: Vec3) -> f64 {
    let between = det::atan2(a.cross(b).length(), a.dot(b));
    between.min(std::f64::consts::PI - between)
}

/// How two surfaces cross over a ball: their normal cones there, proved apart.
#[derive(Clone, Copy, Debug)]
pub struct Crossing {
    /// A lower bound of the angle between the two surfaces at every point of both in the
    /// ball (radians, above zero).
    pub theta: f64,
    /// The two cones' half angles together.
    pub wide: f64,
    /// The two cones' unit axes.
    pub axes: [Vec3; 2],
}

/// Where the intersection of two surfaces runs over a ball ([`crossing_line_in_ball`]).
#[derive(Clone, Copy, Debug)]
pub struct CrossingLine {
    /// A unit direction: the cross product of the two cones' axes.
    pub line: Vec3,
    /// An upper bound, below one, of the sine of the angle between `line` and the tangent
    /// line of the intersection at every point of it in the ball, rounding included.
    pub spread: f64,
}

/// The distance from `p` to the segment from `a` to `b`.
pub fn to_segment(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let ab = b - a;
    let len2 = ab.dot(ab);
    let t = if len2 > 0.0 {
        ((p - a).dot(ab) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (a + ab * t - p).length()
}
