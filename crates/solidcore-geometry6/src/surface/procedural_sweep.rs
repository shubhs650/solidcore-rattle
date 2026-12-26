// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_sweep` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_geometry1::surface::procedural_sweep::*;
pub(crate) use ::solidcore_geometry3::surface::procedural_sweep::*;
pub(crate) use ::solidcore_geometry4::surface::procedural_sweep::*;
pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::*;
use crate::methods::*;

use crate::math::det;
use std::f64::consts::TAU;

use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::blend::fillet_section::recertify::transform_rounding;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::math::gamma;
use crate::nurbs::srf_adv::p6::SweepTrace;
use crate::surface::procedural_blend::{BlendRef, NetScope};
pub mod refined_net;
pub(crate) mod section_order {
    pub(crate) use ::solidcore_geometry1::surface::procedural_sweep::section_order::*;
    pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::section_order::*;
}

pub(crate) use path::PathMotion;
use screw_offset::ScrewOffsetSection;

/// Methods of [`ProceduralSweep`] that need more than its own crate has.
pub trait ProceduralSweepInGeometry6: Sized {
    fn refined_normal_support(
        &mut self,
        k: &Kernel,
        divisions: Option<usize>,
        tolerance: f64,
        station_limit: usize,
        point_limit: usize,
    ) -> Result<BSplineSurface>;
    #[allow(clippy::too_many_arguments)]
    fn refined_normal_support_with_lift(
        &mut self,
        k: &Kernel,
        divisions: Option<usize>,
        tolerance: f64,
        station_limit: usize,
        point_limit: usize,
        lift: ScrewAxialLift,
    ) -> Result<BSplineSurface>;
    #[must_use]
    fn net_answers(&self, k: &Kernel) -> bool;
}

impl ProceduralSweepInGeometry6 for ProceduralSweep {
    /// Build an invariant normal-offset wall's refined support in definition
    /// coordinates. A requested subdivision reconstructs a saved representation;
    /// otherwise the fit budget determines the subdivision count.
    ///
    /// # Errors
    /// Invalid source data, a net exceeding its proof budget, or cancellation.
    fn refined_normal_support(
        &mut self,
        k: &Kernel,
        divisions: Option<usize>,
        tolerance: f64,
        station_limit: usize,
        point_limit: usize,
    ) -> Result<BSplineSurface> {
        self.refined_normal_support_with_lift(
            k,
            divisions,
            tolerance,
            station_limit,
            point_limit,
            ScrewAxialLift::Quadratic,
        )
    }

    /// Build a retained normal-offset support with a specified axial lift representation.
    ///
    /// Both representations keep the original angular chart. The degree is retained by the
    /// control net and lets a reader rebuild older quadratic nets with their original coefficients.
    ///
    /// # Errors
    ///
    /// Those of [`Self::refined_normal_support`].
    #[allow(clippy::too_many_arguments)] // The support budget and chart belong to the same build.
    fn refined_normal_support_with_lift(
        &mut self,
        k: &Kernel,
        divisions: Option<usize>,
        tolerance: f64,
        station_limit: usize,
        point_limit: usize,
        lift: ScrewAxialLift,
    ) -> Result<BSplineSurface> {
        if !(tolerance.is_finite() && tolerance > 0.0) {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "invalid screw refinement tolerance",
            ));
        }
        let station_limit = station_limit.min(12_000);
        let point_limit = point_limit.min(4_000_000);
        let divisions = match divisions {
            Some(n) => n,
            None if lift == ScrewAxialLift::Cubic => {
                refined_net::cubic_subdivisions(self, station_limit, tolerance * 0.5)?
            }
            None => refined_net::subdivisions(self, station_limit, tolerance * 0.5)?,
        };
        let refined = refined_net::build(k, self, divisions, station_limit, point_limit, lift)?;
        if refined.normal_offset_error > tolerance {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "the retained screw chart cannot meet the net tolerance",
            ));
        }
        self.bound = refined.normal_offset_error;
        if let Some(normal) = &mut self.normal {
            normal.fitted_net_bound = Some(refined.fitted_profile_error);
        }
        Ok(refined.net)
    }

    /// Whether the net answers an evaluation on `k`: the innermost [`NetScope`] asks for
    /// a tolerance at or above the bound (the blends' rule,
    /// [`crate::surface::procedural_blend::ProceduralBlend::net_answers`]).
    #[must_use]
    fn net_answers(&self, k: &Kernel) -> bool {
        NetScope::tolerance(k) >= self.bound
    }
}

/// A swept face by its definition: the definition and the net it rides on.
#[derive(Debug, Clone, Copy)]
pub struct SweepRef<'a> {
    pub sweep: &'a ProceduralSweep,
    pub net: &'a BSplineSurface,
}

impl<'a> SweepRef<'a> {
    /// Whether a path definition read at `uv` takes the segment that ends at a joint: the face's
    /// own side at an end of its parameter across the sweep is inward, and the map takes the
    /// face's parameter to the definition's with the sign of its slope `b`, so the face's far end
    /// is the definition's earlier side when `b > 0` and its later side when `b < 0`, and the
    /// face's near end the reverse.
    fn joint_side_is_left(&self, uv: Point2) -> bool {
        let dom = self.net.natural_uv_domain();
        let (x, iv) = if self.sweep.map.swapped {
            (uv.x, dom.u_interval())
        } else {
            (uv.y, dom.v_interval())
        };
        let tol = 1e-12 * (1.0 + iv.max().abs().max(iv.min().abs()));
        let far = x >= iv.max() - tol && x > iv.min();
        let near = x <= iv.min() + tol && x < iv.max();
        let rising = self.sweep.map.b[1] > 0.0;
        (far && rising) || (near && !rising)
    }

    /// The definition.
    #[must_use]
    pub const fn definition(&self) -> &'a ProceduralSweep {
        self.sweep
    }

    /// The net.
    #[must_use]
    pub const fn net(&self) -> &'a BSplineSurface {
        self.net
    }

    /// The net's certified distance from the definition.
    #[must_use]
    pub const fn bound(&self) -> f64 {
        self.sweep.bound
    }

    /// The point at `uv`: the net's where it answers the [`NetScope`] on `k`
    /// ([`ProceduralSweep::net_answers`]), the definition's elsewhere.
    ///
    /// # Errors
    ///
    /// Those of the net's and the definition's evaluations.
    pub fn evaluate_point(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        if self.sweep.net_answers(k) {
            return self.net.evaluate_point(uv);
        }
        self.sweep.evaluate_definition_point(uv)
    }

    /// The partials at `uv` to the first order in each parameter, the net's or the
    /// definition's as [`SweepRef::evaluate_point`] chooses.
    ///
    /// # Errors
    ///
    /// Those of the net's and the definition's evaluations.
    pub fn evaluate(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
    ) -> Result<Vec<Vec<Vec3>>> {
        if self.sweep.net_answers(k) {
            return self.net.evaluate(
                uv,
                highest_u_deriv,
                highest_v_deriv,
                EvaluateFlags::default(),
            );
        }
        self.sweep.evaluate_definition_side(
            uv,
            highest_u_deriv,
            highest_v_deriv,
            self.joint_side_is_left(uv),
        )
    }
}

/// A face by its definition, whatever made it: a blend ([`BlendRef`]) or a sweep
/// ([`SweepRef`]) ([`crate::surface::surface::Surface::procedural_definition`]).
#[derive(Debug, Clone, Copy)]
pub enum DefinitionRef<'a> {
    /// A blend's.
    Blend(BlendRef<'a>),
    /// A sweep's.
    Sweep(SweepRef<'a>),
    /// A certified offset sheet's.
    Offset(&'a crate::surface::offset_definition::OffsetDefinition),
}

impl<'a> DefinitionRef<'a> {
    /// The net's certified distance from the definition.
    #[must_use]
    pub fn bound(&self) -> f64 {
        match self {
            Self::Blend(b) => b.bound(),
            Self::Sweep(s) => s.bound(),
            Self::Offset(o) => o.bound(),
        }
    }

    /// The sweep, for a sweep's face.
    #[must_use]
    pub const fn sweep(&self) -> Option<SweepRef<'a>> {
        match *self {
            Self::Sweep(s) => Some(s),
            Self::Blend(_) | Self::Offset(_) => None,
        }
    }
}
