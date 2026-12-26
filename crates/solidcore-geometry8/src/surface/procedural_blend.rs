// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry1::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry2::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry4::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry5::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry6::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry7::surface::procedural_blend::*;
use crate::methods::*;

pub(crate) mod bead {
    pub(crate) use ::solidcore_base::surface::procedural_blend::bead::*;
    pub(crate) use ::solidcore_geometry2::surface::procedural_blend::bead::*;
}
pub(crate) mod convert {
    pub(crate) use ::solidcore_geometry5::surface::procedural_blend::convert::*;
    pub(crate) use ::solidcore_geometry7::surface::procedural_blend::convert::*;
}
pub mod corner;
pub mod exact;
pub(crate) mod offset {
    pub(crate) use ::solidcore_geometry5::surface::procedural_blend::offset::*;
    pub(crate) use ::solidcore_geometry7::surface::procedural_blend::offset::*;
}

use crate::math::det;
use std::cell::Cell;
use std::sync::Arc;

use crate::blend::fillet_section::section::GnSectionFsg;
use crate::blend::fillet_section::shared_profile::SharedProfile;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, BoundingBoxes, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};
use chamfer::{ChamferDefinition, ChamferSize};
use record::{ChamferKindRecord, ChamferRecord, ChamferSizeRecord};

/// `++s_lLastSerial`: a new identity.
/// The profile both `supports` share for a ball of one radius (`round`), the seeds' feet
/// running at equal parameters of it within `bound`
/// ([`crate::blend::fillet_section::shared_profile`]); `None` for any other definition.
pub fn shared_profile_of(
    k: &Kernel,
    supports: [&Surface; 2],
    sides: [f64; 2],
    seeds: [&BSplineCurve; 2],
    round: bool,
    bound: f64,
) -> Result<Option<SharedProfile>> {
    if !round {
        return Ok(None);
    }
    let [seed0, seed1] = seeds;
    let mut feet = Vec::new();
    for s in seed0.knots(None)?.0 {
        let (w0, w1) = (seed0.evaluate_point(s)?, seed1.evaluate_point(s)?);
        feet.push([w0.x, w0.y, w1.x, w1.y]);
    }
    SharedProfile::of(k, supports, sides, &feet, bound)
}

/// Methods of [`ProceduralBlend`] that need more than its own crate has.
pub trait ProceduralBlendInGeometry8: Sized {
    fn evaluate_definition(
        &self,
        k: &Kernel,
        s: f64,
        t: f64,
        highest_s: usize,
        highest_t: usize,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn evaluate_definition_sided(
        &self,
        k: &Kernel,
        s: f64,
        t: f64,
        highest_s: usize,
        highest_t: usize,
        before: bool,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn evaluate(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn evaluate_simple(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn evaluate_simple_definition(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn evaluate_point(&self, k: &Kernel, uv: Point2) -> Result<Point3>;
    fn calculate_bounding_box(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        req: &BoundingBoxRequest<'_>,
        this: &Surface,
    ) -> Result<BoundingBoxes>;
    fn translated(&self, k: &Kernel, by: Vec3) -> Result<Self>;
    fn transform_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()>;
    fn transform_notifying_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
        notify: &mut EditNotify<'_>,
    ) -> Result<()>;
}

impl ProceduralBlendInGeometry8 for ProceduralBlend {
    /// `EvaluateDefinition`: the definition's partials at `(s, t)`,
    /// `d[i][j] = d^(i+j) S / ds^i dt^j`, `i <= highest_s`, `j <= highest_t`
    /// ([`crate::blend::fillet_section::definition::evaluate_definition`]), on the side
    /// after s where s is one of its stations (`bBefore` FALSE).
    ///
    /// # Errors
    ///
    /// Those of [`crate::blend::fillet_section::definition::evaluate_definition`].
    fn evaluate_definition(
        &self,
        k: &Kernel,
        s: f64,
        t: f64,
        highest_s: usize,
        highest_t: usize,
    ) -> Result<Vec<Vec<Vec3>>> {
        self.evaluate_definition_sided(k, s, t, highest_s, highest_t, false)
    }

    /// `EvaluateDefinition` with its `bBefore` (c5b6bb7): where s is one of its stations
    /// (a support's knot line under a foot, a knot of the leader or the law) the
    /// definition is only as smooth as they are there, its partials on the side after s,
    /// or with `before` on the side before it.
    ///
    /// # Errors
    ///
    /// Those of [`crate::blend::fillet_section::definition::evaluate_definition`].
    fn evaluate_definition_sided(
        &self,
        k: &Kernel,
        s: f64,
        t: f64,
        highest_s: usize,
        highest_t: usize,
        before: bool,
    ) -> Result<Vec<Vec<Vec3>>> {
        crate::blend::fillet_section::definition::evaluate_definition(
            k, self, s, t, highest_s, highest_t, before,
        )
    }

    /// `Evaluate`: the definition's partials at `uv` in the surface's parameters (the
    /// net's where it answers the [`NetScope`], [`ProceduralBlend::net_answers`]). `uv`
    /// is clamped to the domain as the net's evaluation clamps it; with
    /// `non_zero_tangents`, a first partial that vanishes (a degenerate section) is
    /// replaced by the net's.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for `only_upper_half` with different orders; those of the
    /// definition's and the net's evaluations.
    fn evaluate(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>> {
        // the net, within its bound of S, where the caller's scope asks for no more (#2510)
        if self.evaluated_by_net(k) {
            return self
                .net
                .evaluate(uv, highest_u_deriv, highest_v_deriv, flags);
        }
        if flags.only_upper_half && highest_u_deriv != highest_v_deriv {
            return Err(SolidError::invalid_input(
                OP_EVAL,
                "only the upper half needs equal orders",
            ));
        }
        let mut s_uv = uv;
        let domain = self.net.natural_uv_domain();
        if !domain.contains_point(s_uv, 0.0) && !self.net.is_out_of_bounds_enabled() {
            s_uv = domain.clamp_point(s_uv);
        }
        let simple = EvaluateFlags {
            only_upper_half: false,
            ..flags
        };
        let mut d =
            self.evaluate_simple_definition(k, s_uv, highest_u_deriv, highest_v_deriv, simple)?;
        if flags.non_zero_tangents && (highest_u_deriv >= 1 || highest_v_deriv >= 1) {
            let zero = EFF_ZERO * (1.0 + entry(&d, 0, 0).max_dimension());
            let u = highest_u_deriv >= 1 && entry(&d, 1, 0).length() < zero;
            let v = highest_v_deriv >= 1 && entry(&d, 0, 1).length() < zero;
            if u || v {
                let net_flags = EvaluateFlags {
                    only_upper_half: false,
                    non_zero_tangents: true,
                    ..flags
                };
                let net = self.net.evaluate(s_uv, 1, 1, net_flags)?;
                if u {
                    set_entry(&mut d, 1, 0, entry(&net, 1, 0));
                }
                if v {
                    set_entry(&mut d, 0, 1, entry(&net, 0, 1));
                }
            }
        }
        Ok(d)
    }

    /// `EvaluateSimple`: the definition's partials at `uv` (the net's where it answers
    /// the [`NetScope`]), `uv` clamped to the natural domain.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for `only_upper_half` with different orders; those of the
    /// definition's and the net's evaluations.
    fn evaluate_simple(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>> {
        if self.evaluated_by_net(k) {
            return self.net.evaluate_simple(
                uv,
                highest_u_deriv,
                highest_v_deriv,
                flags.u_side == Side::Left,
                flags.v_side == Side::Left,
                flags.only_upper_half,
            );
        }
        self.evaluate_simple_definition(k, uv, highest_u_deriv, highest_v_deriv, flags)
    }

    /// The body of `EvaluateSimple` past its net-scope test.
    fn evaluate_simple_definition(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>> {
        if flags.only_upper_half && highest_u_deriv != highest_v_deriv {
            return Err(SolidError::invalid_input(
                OP_EVAL_SIMPLE,
                "only the upper half needs equal orders",
            ));
        }
        let domain = self.net.natural_uv_domain();
        let s_uv = self.definition_evaluation_domain().clamp_point(uv);
        let st = self.definition_parameters(s_uv);
        let swapped = self.def.swapped;
        let (ls, lt) = if swapped {
            (highest_v_deriv, highest_u_deriv)
        } else {
            (highest_u_deriv, highest_v_deriv)
        };
        // the side of s the partials are taken on: the upper interval of the parameter
        // driving s (FromLeft TRUE) is the side after s where s grows with it (c5b6bb7);
        // at an end of the domain, the side inside it (not the fork's)
        let (along, lo, hi) = if swapped {
            (s_uv.y, domain.min().y, domain.max().y)
        } else {
            (s_uv.x, domain.min().x, domain.max().x)
        };
        let upper = if along >= hi {
            false
        } else if along <= lo {
            true
        } else if swapped {
            flags.v_side == Side::Left
        } else {
            flags.u_side == Side::Left
        };
        let before = upper != (self.def.map_b[0] > 0.0);
        let sd = self.evaluate_definition_sided(k, st.x, st.y, ls, lt, before)?;
        let [b0, b1] = self.def.map_b;
        let mut out = vec![vec![Vec3::ZERO; highest_v_deriv + 1]; highest_u_deriv + 1];
        for (i, row) in out.iter_mut().enumerate() {
            for (j, slot) in row.iter_mut().enumerate() {
                // d/du = b_s d/ds (b_t d/dt when swapped), d/dv the other
                let (a, b) = if swapped { (j, i) } else { (i, j) };
                let scale = pow_index(b0, a) * pow_index(b1, b);
                *slot = entry(&sd, a, b) * scale;
            }
        }
        Ok(out)
    }

    /// `EvaluatePoint`: the definition's point at `uv` (the net's where it answers the
    /// [`NetScope`]).
    ///
    /// # Errors
    ///
    /// Those of the definition's and the net's evaluations.
    fn evaluate_point(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        if self.evaluated_by_net(k) {
            return self.net.evaluate_point(uv);
        }
        let st = self.definition_parameters(uv);
        let d = self.evaluate_definition(k, st.x, st.y, 0, 0)?;
        Ok(entry(&d, 0, 0))
    }

    /// `CalculateBoundingBox`: the net's boxes (`SmBSplineSurface::CalculateBoundingBox`
    /// run for `this`, the surface holding the blend, whose virtual `IsKindOf` and
    /// `EvaluateNormal` the polar box takes) grown by the bound, so the normal and pseudo
    /// boxes hold the definition's points.
    ///
    /// # Errors
    ///
    /// Those of the net's boxes.
    fn calculate_bounding_box(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        req: &BoundingBoxRequest<'_>,
        this: &Surface,
    ) -> Result<BoundingBoxes> {
        let mut r = self
            .net
            .calculate_bounding_box_of(k, uv_domain, req, Some(this))?;
        if let Some(b) = r.normal.as_mut() {
            b.expand_absolute(self.def.bound);
        }
        if let Some(b) = r.pseudo.as_mut() {
            b.expand_absolute(self.def.bound);
        }
        Ok(r)
    }

    /// The blend moved by `by` (its supports, leader and net), its bound as it is: the
    /// blend in another frame ([`crate::blend::fillet_section::recertify`]).
    ///
    /// # Errors
    ///
    /// Those of the supports', the leader's and the net's transforms.
    fn translated(&self, k: &Kernel, by: Vec3) -> Result<Self> {
        let place = Axis2Placement::from_stored(by, Vec3::X, Vec3::Y);
        let mut moved = self.clone();
        for support in &mut moved.def.supports {
            support.transform_at_depth(k, &place, None, 1)?;
        }
        moved.def.leader.transform(&place, None)?;
        moved.net.transform(&place, None)?;
        moved.def.shared = moved.def.shared_again(k)?;
        moved.renew();
        Ok(moved)
    }

    /// `Transform`: a rigid motion with a uniform scale; the supports, the leader and
    /// the net move alike, the radius and the bound scale, and the bound takes in the
    /// motion's rounding where the round now lies (#2388; the bound is of the round's own
    /// frame, which moves with it).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a scale that is not uniform and positive; those of the supports',
    /// the leader's, the law's and the net's transforms.
    fn transform_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()> {
        self.transform_notifying_at_depth(k, rotate_n_move, scale, depth, &mut |_| Ok(()))
    }

    /// [`ProceduralBlend::transform_at_depth`] with the edit notifications of the net's
    /// transform ([`BSplineSurface::transform_notifying`]) sent through `notify`.
    ///
    /// # Errors
    ///
    /// Those of [`ProceduralBlend::transform_at_depth`] and of `notify`.
    fn transform_notifying_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
        notify: &mut EditNotify<'_>,
    ) -> Result<()> {
        let mut factor = 1.0;
        if let Some(sc) = scale {
            #[allow(clippy::neg_cmp_op_on_partial_ord)] // the fork's NaN-refusing test
            if !are_same(sc.x, sc.y) || !are_same(sc.x, sc.z) || !(sc.x > EFF_ZERO) {
                return Err(SolidError::surface(
                    OP_TRANSFORM,
                    SurfaceFailure::ScaleNotUniform,
                ));
            }
            factor = sc.x;
        }
        for support in &mut self.def.supports {
            support.transform_at_depth(k, rotate_n_move, scale, depth + 1)?;
        }
        self.def.leader.transform(rotate_n_move, scale)?;
        if factor != 1.0 {
            if let Some(law) = self.def.law.as_mut() {
                law.transform(&Axis2Placement::default(), scale)?;
            }
        }
        for r in &mut self.def.offsets {
            *r *= factor;
        }
        self.def.chamfer = self.def.chamfer.map(|c| c.scaled(factor));
        self.renew();
        self.net.transform_notifying(rotate_n_move, scale, notify)?;
        // (#2388) the bound is taken in the round's own frame, which moves with it: it
        // scales, and takes in the motion's own rounding where the round now lies
        self.def.bound = self.def.bound * factor
            + crate::blend::fillet_section::recertify::transform_rounding(&self.net)?;
        // (the old rule's plane is the unmoved supports': where deriving it again fails, as
        // on a cancel, the moved definition keeps the general system)
        match self.def.shared_again(k) {
            Ok(shared) => self.def.shared = shared,
            Err(error) => {
                self.def.shared = None;
                return Err(error);
            }
        }
        Ok(())
    }
}

/// Methods of [`KeptDefinition`] that need more than its own crate has.
pub trait KeptDefinitionInGeometry8: Sized {
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()>;
}

impl KeptDefinitionInGeometry8 for KeptDefinition {
    /// Moves the definition with its net ([`exact::ExactRound::transform`],
    /// [`corner::CornerDefinition::transform`],
    /// [`crate::surface::procedural_sweep::ProceduralSweep::transform`],
    /// [`crate::offset::draft::definition::DraftDefinition::transform`],
    /// [`crate::sweep::section_blend::SectionBlendDefinition::transform`]).
    ///
    /// # Errors
    ///
    /// Those of the motions.
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()> {
        match self {
            Self::Round(r) => r.transform(k, rotate_n_move, scale, depth),
            Self::Corner(c) => c.transform(k, rotate_n_move, scale, depth),
            Self::Sweep(s) => s.transform(rotate_n_move, scale),
            Self::Draft(d) => d.transform(k, rotate_n_move, scale, depth),
            Self::SectionBlend(b) => {
                b.transform(rotate_n_move, scale);
                Ok(())
            }
            Self::FootBlend(b) => b.transform(rotate_n_move, scale),
            Self::Offset(o) => o.transform(k, rotate_n_move, scale, depth),
        }
    }
}

/// Methods of [`BlendDefinition`] that need more than its own crate has.
pub trait BlendDefinitionInGeometry8: Sized {
    fn shared_again(&self, k: &Kernel) -> Result<Option<SharedProfile>>;
}

impl BlendDefinitionInGeometry8 for BlendDefinition {
    /// The shared profile of the definition's supports as they now stand, derived as
    /// [`ProceduralBlend::create`] derives it, so as a read of the definition's record does: a
    /// motion derives it again rather than move it, and the moved definition evaluates bit for
    /// bit as its record read back (docs/definitions-and-certificates.md §7, invariant 9).
    fn shared_again(&self, k: &Kernel) -> Result<Option<SharedProfile>> {
        let [s0, s1] = &self.supports;
        let [seed0, seed1] = &self.seeds;
        shared_profile_of(
            k,
            [&**s0, &**s1],
            self.sides,
            [seed0, seed1],
            self.order == 1 && self.law.is_none(),
            self.bound,
        )
    }
}
