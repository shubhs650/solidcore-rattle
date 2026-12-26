// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::ball_patch` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::ball_patch::*;
pub(crate) use ::solidcore_geometry5::surface::ball_patch::*;
use crate::methods::*;

use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::eval;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::p2::ControlPointForm;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::surface::surface::Surface;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// Methods of [`BallPatch`] that need more than its own crate has.
pub trait BallPatchInGeometry8: Sized {
    fn normal_side(&self, k: &Kernel) -> Result<f64>;
    #[must_use]
    fn offset_collapses(&self, k: &Kernel, signed_offset_distance: f64, tol: f64) -> bool;
}

impl BallPatchInGeometry8 for BallPatch {
    /// `NormalSide`: which way the patch's normal points at the middle of its domain,
    /// `+1` away from the centre, `-1` towards it (`SmBSplineSurface::EvaluatePoint` and
    /// `EvaluateNormal` from the left).
    fn normal_side(&self, k: &Kernel) -> Result<f64> {
        let mid = self.net.natural_uv_domain().evaluate(0.5, 0.5);
        let net = Surface::from(self.net.clone());
        let at = net.evaluate_point(k, mid)?;
        let normal = net.evaluate_normal(k, mid, Side::Left, Side::Left)?;
        Ok(if normal.dot(at - self.centre) >= 0.0 {
            1.0
        } else {
            -1.0
        })
    }

    /// `OffsetCollapses`: whether the offset by `signed_offset_distance` leaves a radius
    /// `R + s d` of `tol` or less; `false` where the normal's side cannot be evaluated.
    #[must_use]
    fn offset_collapses(&self, k: &Kernel, signed_offset_distance: f64, tol: f64) -> bool {
        let Ok(side) = self.normal_side(k) else {
            return false;
        };
        self.radius + side * signed_offset_distance <= tol
    }
}
