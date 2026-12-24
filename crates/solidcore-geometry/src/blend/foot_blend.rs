// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::foot_blend` has in this crate, besides all that the crates below have under this name.


pub mod bead_end;
pub use bead_end::BeadEnd;
use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::{Bound, Failure, Fit, FitMeasure, Result, Site, SolidError, TargetEdge};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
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
use crate::surface::surface::Surface;
use crate::sweep::section_blend::Motion;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{Brep, EdgeId, FaceId, LoopId};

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

/// A foot blend's section face's definition (#15129), kept on its net: the supports by value
/// and their sides, the leader (the joint edge's curve as its B-spline form) and the face's
/// piece of it, the legs, the bead's face (one arc's sagitta, or two halves'), the weld's spans
/// and end shapes, the face's leg law
/// where it is a shaped end's zone ([`FootRamp`]), the fit tolerance, and the motions the net
/// took since it was made, in order. The net is [`FootBlend::section_face`] of the piece made
/// from these (under its leg law), then each motion; for a face of two halves, the half the
/// face is of that net ([`FootBlendDefinition::half`]). No part is read: the sides stand in for
/// the faces' directions off the edge.
#[derive(Debug, Clone)]
pub struct FootBlendDefinition {
    pub supports: [Surface; 2],
    pub sides: [f64; 2],
    pub leader: BSplineCurve,
    pub interval: [f64; 2],
    pub legs: [f64; 2],
    pub face: BeadFace,
    pub spans: Vec<[f64; 2]>,
    pub ends: [BeadEnd; 2],
    pub ramp: Option<FootRamp>,
    pub half: Option<usize>,
    pub tol: f64,
    pub motions: Vec<Motion>,
}

/// The parts of a [`FootBlendDefinition`], as a record holds them.
#[derive(Debug, Clone)]
pub struct FootBlendParts {
    /// The supports S1, S2.
    pub supports: [Surface; 2],
    /// Each face's side, `+1` or `-1` ([`FootSide::side`]).
    pub sides: [f64; 2],
    /// The leader.
    pub leader: BSplineCurve,
    /// The face's piece of the leader's parameter.
    pub interval: [f64; 2],
    /// The legs.
    pub legs: [f64; 2],
    /// The bead's face: one arc, or two halves.
    pub face: BeadFace,
    /// The weld's spans, as the leader's parameters.
    pub spans: Vec<[f64; 2]>,
    /// The end shape at each span's start and end.
    pub ends: [BeadEnd; 2],
    /// The face's leg law, where it is a shaped end's zone (its piece is the zone).
    pub ramp: Option<FootRamp>,
    /// Which half of a face of two halves the face is ([`SectionFace::half`]); `None` for
    /// one arc's whole section.
    pub half: Option<usize>,
    /// The fit tolerance.
    pub tol: f64,
    /// The motions, in order.
    pub motions: Vec<Motion>,
}

impl FootBlendDefinition {
    /// A definition from its parts, as a record holds them; not checked here: the rebuild
    /// ([`FootBlendDefinition::rebuild`]) refuses what the foot blend refuses, and
    /// [`FootBlendDefinition::recertify`] a net that is not the rebuilt one.
    #[must_use]
    pub fn from_parts(parts: FootBlendParts) -> Self {
        Self {
            supports: parts.supports,
            sides: parts.sides,
            leader: parts.leader,
            interval: parts.interval,
            legs: parts.legs,
            face: parts.face,
            spans: parts.spans,
            ends: parts.ends,
            ramp: parts.ramp,
            half: parts.half,
            tol: parts.tol,
            motions: parts.motions,
        }
    }

    /// The parts, as a record holds them.
    #[must_use]
    pub fn parts(&self) -> FootBlendParts {
        FootBlendParts {
            supports: self.supports.clone(),
            sides: self.sides,
            leader: self.leader.clone(),
            interval: self.interval,
            legs: self.legs,
            face: self.face,
            spans: self.spans.clone(),
            ends: self.ends,
            ramp: self.ramp,
            half: self.half,
            tol: self.tol,
            motions: self.motions.clone(),
        }
    }

    /// Support `i`'s surface (0 or 1), where the bead was made: before its motions
    /// ([`Self::transform`]).
    #[must_use]
    pub fn support(&self, i: usize) -> Option<&Surface> {
        self.supports.get(i)
    }

    /// The legs.
    #[must_use]
    pub const fn legs(&self) -> [f64; 2] {
        self.legs
    }

    /// The sagitta: the arc's, or the first half's of two ([`Self::face`] has both).
    #[must_use]
    pub const fn sagitta(&self) -> f64 {
        match self.face {
            BeadFace::Arc(sagitta) | BeadFace::Halves([sagitta, _]) => sagitta,
        }
    }

    /// The bead's face: one arc, or two halves.
    #[must_use]
    pub const fn face(&self) -> BeadFace {
        self.face
    }

    /// The weld's spans, as the leader's parameters.
    #[must_use]
    pub fn spans(&self) -> &[[f64; 2]] {
        &self.spans
    }

    /// The end shape at each span's start and end.
    #[must_use]
    pub const fn ends(&self) -> [BeadEnd; 2] {
        self.ends
    }

    /// The face's piece of the leader's parameter.
    #[must_use]
    pub const fn interval(&self) -> [f64; 2] {
        self.interval
    }

    /// The face's leg law, where it is a shaped end's zone.
    #[must_use]
    pub const fn ramp(&self) -> Option<FootRamp> {
        self.ramp
    }

    /// Which half of a face of two halves the face is (0: foot 1 to the chord's middle, 1: the
    /// middle to foot 2); `None` for one arc's whole section.
    #[must_use]
    pub const fn half(&self) -> Option<usize> {
        self.half
    }

    /// The net's distance from the definition it states: the fit tolerance, checked at the
    /// midpoints between the stations when the net was made (sampled, not proved: the
    /// certificate follows). In a shaped end's zone it stays a stated bound
    /// ([`Self::is_uncertified`]).
    #[must_use]
    pub const fn bound(&self) -> f64 {
        self.tol
    }

    /// Whether the net's bound is stated, not proved: a shaped end's zone (its leg law,
    /// [`Self::ramp`]), whose net runs through sampled rows nearer the tip than the feet's
    /// proof reaches and is checked against the tolerance at samples only, as a blend built
    /// with "Certify geometry" off is (docs/definitions-and-certificates.md §4.7). Proving it
    /// cost more than the speed rule allows (#26408), so such a face is marked, never
    /// certified: what lists unproved faces lists it.
    #[must_use]
    pub const fn is_uncertified(&self) -> bool {
        self.ramp.is_some()
    }

    /// The rounding [`FootBlendDefinition::recertify`] allows between a net and its rebuild:
    /// `1e-8 (1 + the net's size)`, the size the larger leg plus the largest coordinate of
    /// the leader's point at the piece's start.
    pub fn allowance(&self) -> f64 {
        let [a, _] = self.interval;
        let [z1, z2] = self.legs;
        let size = z1.max(z2)
            + self
                .leader
                .evaluate_point(a)
                .map_or(0.0, Point3::max_dimension);
        1e-8 * (1.0 + size)
    }

    /// Whether the definition follows a motion of its net with the scale `scale`: none, or 1
    /// on every axis within [`crate::math::EFF_ZERO`]. Within, not exactly: `transform_matrix`
    /// passes a rotation's rows' lengths as the scale, and they are 1 to rounding only (it
    /// takes rows square to each other within the same `EFF_ZERO` as no shear). Such a scale
    /// is kept in the motion and replayed on the rebuilt net, so the net is still the
    /// definition's; it moves a leg by less than a millionth of a millionth of itself, far
    /// below the rounding [`FootBlendDefinition::recertify`] allows.
    #[must_use]
    pub fn follows(scale: Option<Vec3>) -> bool {
        scale.is_none_or(|s| {
            [s.x, s.y, s.z]
                .iter()
                .all(|c| (c - 1.0).abs() <= crate::math::EFF_ZERO)
        })
    }

    /// Moves the definition with its net (`Transform`): the motion is kept, to be replayed on
    /// the rebuilt net, as a section blend's is
    /// ([`crate::sweep::section_blend::SectionBlendDefinition::transform`]). The supports and
    /// the leader stay where the bead was made (the rebuild makes the net there, then moves
    /// it), so [`Self::support`] is not the moved face's support.
    ///
    /// # Errors
    ///
    /// Native invalid input for a motion that is not rigid ([`Self::follows`]: a scale other
    /// than 1, a mirror): the legs, the sagitta and the bound would no longer be the net's. A
    /// face does not ask for one
    /// ([`crate::surface::procedural_blend::KeptDefinition::follows`] leaves the definition
    /// behind).
    pub fn transform(
        &mut self,
        rotate_n_move: &crate::geom::axis2_placement::Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()> {
        if !Self::follows(scale) {
            return Err(SolidError::invalid_input(
                OP,
                "a weld bead's definition moves only rigidly",
            ));
        }
        self.motions.push(Motion {
            rotate_n_move: *rotate_n_move,
            scale,
        });
        Ok(())
    }
}
