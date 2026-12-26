// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::foot_blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::blend::foot_blend::*;

pub(crate) use bead_end::BeadEnd;
use crate::blend::fillet_section::interval::Ivl;
use crate::error::blend::BlendFailure;
use crate::error::{Bound, Failure, Fit, FitMeasure, Result, Site, SolidError, TargetEdge};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::EFF_ZERO_RAD;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::surface::procedural_blend::bead::{
    half_bound, half_sagitta_bound, overhang_bound, planar_half_bound, sagitta_bound, BeadFace,
    BeadFaceExt, HALF_WEIGHT_ROUNDING, MIN_HALF_WEIGHT,
};
use crate::surface::surface::p5::DropPointOptions;
use crate::sweep::section_blend::Motion;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::EdgeId;
use crate::topology::FaceId;
use crate::topology::LoopId;

pub const OP: &str = "blend::foot_blend";

/// A shaped end's leg law (#15129): over the leader's parameters from `full` (the whole
/// section) to `tip` (the root alone), the legs and the sagitta are the weld's times
/// [`FootRamp::share`]. `x`, the fraction of the zone's parameters from the tip, runs from 0 at
/// the tip to 1 at `full`; a taper's share is `x`, a rounded end's `sin(theta)` with
/// `x = 1 - cos(theta)`. The zone is set by arc length where the bead is made (a taper's as
/// long as the bead is high, a rounded end's one bead reach), and kept as these parameters.
/// The zone's net runs over its piece, in the leader's parameter for a taper and evenly in the
/// angle for a rounded end ([`FootRamp::station_of`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FootRamp {
    /// Where the whole section stands: the zone's other end from the tip.
    pub full: f64,
    /// Where the bead ends in a point on the root.
    pub tip: f64,
    /// The shape: [`BeadEnd::Taper`] or [`BeadEnd::Round`].
    pub shape: BeadEnd,
}

impl FootRamp {
    /// The fraction of the zone's parameters from the tip to `t`, clamped to `0..=1`.
    fn x(&self, t: f64) -> f64 {
        let length = self.full - self.tip;
        if length == 0.0 {
            return 1.0;
        }
        ((t - self.tip) / length).clamp(0.0, 1.0)
    }

    /// The share of the weld's legs and sagitta at the leader's parameter `t`: 0 at the tip, 1
    /// at `full` and past it.
    #[must_use]
    pub fn share(&self, t: f64) -> f64 {
        let x = self.x(t);
        match self.shape {
            BeadEnd::Square => 1.0,
            BeadEnd::Taper => x,
            BeadEnd::Round => (x * (2.0 - x)).max(0.0).sqrt(),
        }
    }

    /// The leader's parameter where the zone's net stands at its own parameter `u` (over the
    /// zone's piece): `u` itself for a taper; for a rounded end the net runs evenly in the
    /// angle, `u` from the tip at `theta = (pi / 2) (u - tip) / (full - tip)`, so its curves
    /// follow `sin(theta)` and `1 - cos(theta)`, smooth to the tip (in the leader's parameter
    /// the toe would move as the square root of the distance from it).
    #[must_use]
    pub fn station_of(&self, u: f64) -> f64 {
        let length = self.full - self.tip;
        if self.shape != BeadEnd::Round || length == 0.0 {
            return u;
        }
        let s = ((u - self.tip) / length).clamp(0.0, 1.0);
        if s >= 1.0 {
            return self.full;
        }
        if s <= 0.0 {
            return self.tip;
        }
        self.tip + length * (1.0 - det::cos(0.5 * core::f64::consts::PI * s))
    }

    /// The zone's `n + 1` stations `(u, t)`, ascending: the net's parameter evenly over the
    /// piece, the leader's where it stands ([`Self::station_of`]).
    pub fn stations(&self, n: usize) -> Vec<(f64, f64)> {
        let n = n.max(1);
        let [lo, hi] = self.piece();
        (0..=n)
            .map(|i| {
                let u = if i == n {
                    hi
                } else {
                    lo + (hi - lo) * i as f64 / n as f64
                };
                (u, self.station_of(u))
            })
            .collect()
    }

    /// The zone's parameters, ascending.
    pub fn piece(&self) -> [f64; 2] {
        [self.full.min(self.tip), self.full.max(self.tip)]
    }

    /// The leader's parameter at which the share is `q` (taken between 0 and 1): the inverse
    /// of [`Self::share`].
    pub fn at_share(&self, q: f64) -> f64 {
        let q = q.clamp(0.0, 1.0);
        let x = match self.shape {
            BeadEnd::Square => 0.0,
            BeadEnd::Taper => q,
            BeadEnd::Round => 1.0 - (1.0 - q * q).max(0.0).sqrt(),
        };
        self.tip + (self.full - self.tip) * x
    }
}
