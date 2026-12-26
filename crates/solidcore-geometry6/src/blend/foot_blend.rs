// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::foot_blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::blend::foot_blend::*;
pub(crate) use ::solidcore_geometry4::blend::foot_blend::*;

pub(crate) use bead_end::BeadEnd;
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
