// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::path` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::curve::path::*;
pub(crate) use ::solidcore_geometry7::curve::path::*;
use crate::methods::*;

use std::f64::consts::TAU;

use crate::curve::arc::{arcs_on_one_circle, at_angle, ArcDefinition};
use crate::curve::curve::p3::compute_crvs_normal;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::Ellipse;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{
    distance, dot, gamma, one_minus_dot, unit, unit_error, unit_error_of, Bounded, Verdict,
};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;

/// One piece of a path: its curve, and for an arc its definition, the curve made from
/// it ([`Ellipse::arc`]) so the two agree by construction.
#[derive(Debug, Clone)]
pub struct PathPiece {
    curve: Curve,
    arc: Option<ArcDefinition>,
}

impl PathPiece {
    /// A curve as given, read as itself (an arc's curve without its definition is no
    /// arc here).
    #[must_use]
    pub const fn of_curve(curve: Curve) -> Self {
        Self { curve, arc: None }
    }

    /// The arc of a definition, its curve made by [`Ellipse::arc`]. TODO(d0b44726f): the
    /// path queries compare the curve's ends with the definition's circle, so they take
    /// the curve on it (bound 0 by its label until the rebase onto d0b44726f).
    ///
    /// # Errors
    ///
    /// Those of [`Ellipse::arc`].
    pub fn of_arc(k: &Kernel, arc: &ArcDefinition) -> Result<Self> {
        Ok(Self {
            curve: Curve::from(Ellipse::arc(k, arc)?),
            arc: Some(*arc),
        })
    }

    /// The curve.
    #[must_use]
    pub const fn curve(&self) -> &Curve {
        &self.curve
    }

    /// The arc's definition, for a piece made as an arc.
    #[must_use]
    pub const fn arc(&self) -> Option<&ArcDefinition> {
        self.arc.as_ref()
    }
}
