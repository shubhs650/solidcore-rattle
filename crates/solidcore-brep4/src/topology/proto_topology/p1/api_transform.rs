// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p1::api_transform` has in this crate, besides all that the crates below have under this name.


use crate::curve::composite_curve::p1::TYPE as COMPOSITE_CURVE_TYPE;
use crate::curve::crv_in_volume::CrvInVolume;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::Curve;
use crate::curve::line::Line;
use crate::curve::projected_curve::ProjectedCurve;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::tol::are_same;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::query::poly::{PolyBrep, PolyNotifyEnv};
use crate::surface::surface::p2::SRF_IN_VOLUME_TYPE;
use crate::surface::surface::Surface;
use crate::topology::topology::TopologyRecords;

const OP: &str = "topology::proto_topology::p1::transform_independent_object";
pub const OP_ROTATE: &str = "topology::proto_topology::p1::api_rotate";

/// The object an API transformation acts on (the `SmObject*` of
/// `sm_TransformIndependentObject`, by kind).
pub enum TransformObject<'a> {
    /// An `SmBrep`.
    Brep(&'a mut crate::topology::Brep),
    /// An `SmPolyBrep` (with what its notifications need; see [`PolyBrepTarget`]).
    PolyBrep(&'a mut dyn PolyBrepTransform),
    /// An `SmCurve`.
    Curve(&'a mut Curve),
    /// An `SmSurface`.
    Surface(&'a mut Surface),
    /// Any other object.
    Other,
}

impl core::fmt::Debug for TransformObject<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Brep(_) => f.write_str("Brep"),
            Self::PolyBrep(_) => f.write_str("PolyBrep"),
            Self::Curve(c) => f.debug_tuple("Curve").field(c).finish(),
            Self::Surface(s) => f.debug_tuple("Surface").field(s).finish(),
            Self::Other => f.write_str("Other"),
        }
    }
}

/// A poly B-rep as [`transform_independent_object`] moves it (`SmPolyBrep::Transform`).
pub trait PolyBrepTransform {
    /// `SmPolyBrep::Transform(crRotateNMove, cpOptScale)`.
    ///
    /// # Errors
    ///
    /// Those of [`PolyBrep::transform`].
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()>;
}

/// A [`PolyBrep`] with the environment its edit notifications go to.
pub struct PolyBrepTarget<'a, 'e, R: ?Sized, T> {
    /// The poly B-rep.
    pub brep: &'a mut PolyBrep,
    /// Its notification environment.
    pub env: &'a mut PolyNotifyEnv<'e, R, T>,
}

impl<R: TopologyRecords + ?Sized, T> PolyBrepTransform for PolyBrepTarget<'_, '_, R, T> {
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()> {
        self.brep.transform(k, self.env, rotate_n_move, scale)
    }
}

/// `SM_ERR_INVALID_INPUT` as returned by the API functions.
pub const fn invalid(reason: &'static str) -> SolidError {
    SolidError::InvalidInput {
        operation: OP,
        reason,
    }
}

/// `sm_IsUniformPositiveScale`: equal components (to the scaled zero), positive.
pub fn is_uniform_positive_scale(scale: Vec3) -> bool {
    are_same(scale.x, scale.y) && are_same(scale.x, scale.z) && scale.x > EFF_ZERO
}
