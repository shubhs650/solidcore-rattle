// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::ellipse::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::ellipse::p2::*;
pub(crate) use ::solidcore_geometry6::curve::ellipse::p2::*;
pub(crate) use ::solidcore_geometry8::curve::ellipse::p2::*;
use crate::methods::*;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::{self as curve_base, CIRCLE_TYPE, ELLIPSE_TYPE};
use crate::curve::curve::p3::local_curve_solve;
use crate::curve::curve::p4::is_closed_base;
use crate::curve::line::{CurveLocationType, Line};
use crate::error::curve::{CurveFailure, FastDropBlock};
use crate::error::{ignore_status, Failure, Result, SolidError};
use crate::geom::assert_array::labels::POLAR_CONVERSION_TYPE;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    circle_coplanar_circle_intersect_in_contact, line_coplanar_circle_intersect_distinct,
    line_coplanar_ellipse_touch, line_plane_intersect, point_project_to_plane,
    transform_point_to_start_plane, vector_project_to_plane, CircleCircle,
};
use crate::geom::geom_utility::p2::{intersect_two_planes, PlanesIntersection};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::tol::{
    are_same, are_same_to_tol, context_zone_tol_3d, is_zero, is_zero_to_tol, SmallTopoType,
};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{
    max2, min2, rad_to_deg, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQ, EFF_ZERO_SQRT,
    HALF_PI, PI, TWO_PI,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOW;

/// Methods of [`PolarConversion`] that need more than its own crate has.
pub trait PolarConversionInGeometry9Part2: Sized {
    fn convert_to_nurbs_parameter_or_written(
        &self,
        k: &Kernel,
        curve: &Ellipse,
        polar_param_deg: f64,
        zone_tol: f64,
    ) -> Result<Option<f64>>;
}

impl PolarConversionInGeometry9Part2 for PolarConversion {
    /// [`Self::convert_to_nurbs_parameter`] for a caller that ignores its status: the
    /// parameter, or after a failure the value upstream had already written to
    /// `rdNurbsParameter` (the polar table's guess; `None` when nothing was written,
    /// an uninitialised value upstream).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] only.
    fn convert_to_nurbs_parameter_or_written(
        &self,
        k: &Kernel,
        curve: &Ellipse,
        polar_param_deg: f64,
        zone_tol: f64,
    ) -> Result<Option<f64>> {
        let mut written = None;
        let result =
            self.convert_to_nurbs_parameter_into(k, curve, polar_param_deg, zone_tol, &mut written);
        charge_query(k, Some(0), OP_TO_NURBS)?;
        match result {
            Ok((t, _)) => Ok(Some(t)),
            Err(e) if e.is_unported_or_cancelled() => Err(e),
            Err(_) => Ok(written),
        }
    }
}

/// Methods of [`Ellipse`] that need more than its own crate has.
pub trait EllipseInGeometry9Part3: Sized {
    fn create_mirror_curve(&self, k: &Kernel, mirror_plane: &Axis2Placement) -> Result<Self>;
}

impl EllipseInGeometry9Part3 for Ellipse {
    /// A copy mirrored about the XY plane of `mirror_plane`, still an ellipse (a circle
    /// stays a circle): its origin, X axis and Y axis mirrored, its radii, angular domain
    /// and `inside_out` as they were, an existing NURB mirrored with it, a missing one
    /// made from the mirrored placement (so the copy can be evaluated). The mirrored axes
    /// are a right-handed placement whose normal `X × Y` is the reverse of the mirrored
    /// normal, so each angle (and each NURB parameter) is the mirror of the same point and
    /// the edge intervals stay valid. Not upstream (WR-21139, after WR-784 for lines):
    /// `SmBSplineCurve::CreateMirrorCurve`, which an ellipse inherits, gives the plain
    /// rational B-spline of the ellipse's NURB.
    ///
    /// # Errors
    ///
    /// [`CurveFailure::Defect`] (`SM_ERR`) when the mirrored placement cannot be set; those of
    /// [`Ellipse::copy`], [`BSplineCurve::create_mirror_curve`] and [`Ellipse::make_nurb`].
    fn create_mirror_curve(&self, k: &Kernel, mirror_plane: &Axis2Placement) -> Result<Self> {
        let mut ellipse = self.copy(k)?;
        let mut position = Axis2Placement::IDENTITY;
        position
            .set_canonical(
                mirror_plane.mirror_point(self.position.origin()),
                mirror_plane.mirror_vector(self.position.x_axis()),
                mirror_plane.mirror_vector(self.position.y_axis()),
            )
            .map_err(|e| {
                Failure::new(
                    OP_MIRROR,
                    CurveFailure::Defect {
                        why: "the mirror of the ellipse's placement was refused as a placement, \
                              though a reflection keeps its axes unit and perpendicular",
                    },
                )
                .caused_by(e)
                .into_error()
            })?;
        ellipse.position = position;
        if self.base.nurb.is_some() {
            ellipse.base = self.base.create_mirror_curve(mirror_plane)?;
            ellipse.notify_post_edit(k)?;
        } else {
            // the B-spline mirror made the NURB first, so its result could be evaluated:
            // keep that, from the mirrored placement
            ellipse.make_nurb(k)?;
        }
        Ok(ellipse)
    }
}
