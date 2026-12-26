// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_revolution::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::surf_of_revolution::p2::*;

use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_OUTSIDE_OF_DOMAIN};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{line_point_distance, StartPlanePoint};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Point3;
use crate::kernel::Kernel;
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::LocationType;
use crate::nurbs::b_spline_surface::{BSplineSurface, IsoCurveOptions, SurfParamType};
use crate::surface::plane::p2::PlaneOwner;
use crate::surface::surface::p2::Surface;
use crate::surface::surface::p2::SurfaceIntersection;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;

use super::p1::gen_base;
use super::p1::gen_base_mut;
use super::p1::gen_step_interval;
use super::p1::not_b_spline;
use super::p1::SurfOfRevolution;
use super::p1::SweepIsoFn;

use crate::error::surface::SurfaceFailure;

impl SurfOfRevolution {

    /// Not upstream (WR-700, the fork's tangency-labs/smlib@6f811b8,
    /// `SmSurfOfRevolution::TrimKeepsParameterization`): whether
    /// [`Self::trim_with_domain`] to `trim_domain` keeps the surface's
    /// parameterization, so curves made on its parameters (a face's trim curves) still
    /// lie on it. `natural` is the surface's `GetNaturalUVDomain` now. It is true where
    /// the rotation's range stays as it is (within `SM_EFF_ZERO_PARAM` both ways) and the
    /// generator is untrimmed or a line: the trim rebuilds a circle's arcs over a smaller
    /// angle with another rational parameterization, and a line over the image of the
    /// trim interval under its affine map.
    #[must_use]
    pub fn trim_keeps_parameterization(&self, natural: &Extent2d, trim_domain: &Extent2d) -> bool {
        let (rot_now, rot_new, gen_now, gen_new) = if self.swap_uv {
            (
                natural.v_interval(),
                trim_domain.v_interval(),
                natural.u_interval(),
                trim_domain.u_interval(),
            )
        } else {
            (
                natural.u_interval(),
                trim_domain.u_interval(),
                natural.v_interval(),
                trim_domain.v_interval(),
            )
        };

        // the same rotation range (as TrimWithDomain tells an untrimmed domain)
        if !rot_now.is_contained_by(&rot_new, EFF_ZERO_PARAM)
            || !rot_new.is_contained_by(&rot_now, EFF_ZERO_PARAM)
        {
            return false;
        }

        // the generator untrimmed, or a line
        if gen_now.is_contained_by(&gen_new, EFF_ZERO_PARAM)
            && gen_new.is_contained_by(&gen_now, EFF_ZERO_PARAM)
        {
            return true;
        }
        matches!(
            self.gen_curve.as_ref().map(Curve::kind),
            Some(CurveKind::Line(_))
        )
    }

    /// The point turned about the axis onto the start (X/Z) plane, as
    /// [`Self::transform_point_to_start_plane`] turns it onto the +X half plane, with
    /// its angles in the sweep interval, and also onto the -X half plane (WR-738), at
    /// the angles 180 degrees on: the point's
    /// circle about the axis meets the generator's plane in these two points, and a
    /// generator that crosses the axis reaches either (the surface's points on its
    /// other side are `Rz(u) λ(v)` with `λ(v)` on the -X half plane). The +X one comes
    /// first, as upstream, so a point that lies on the generator there keeps
    /// upstream's parameters; upstream turns the point onto the +X half plane only,
    /// and refuses the points of the other side.
    ///
    /// # Errors
    ///
    /// Those of [`Self::transform_point_to_start_plane`].
    pub fn start_plane_sides(&self, point: Point3, tol_3d: f64) -> Result<Vec<StartPlanePoint>> {
        let near = self.transform_point_to_start_plane(point, tol_3d, false)?;
        // `p` turned by 180 degrees about the axis: mirrored through its foot on it
        let origin = self.position.origin();
        let z_axis = self.position.z_axis();
        let half_turn = |p: Point3| 2.0 * (origin + (p - origin).dot(z_axis) * z_axis) - p;
        let mut far = self.transform_point_to_start_plane(half_turn(point), tol_3d, false)?;
        far.point = half_turn(near.point);
        Ok(vec![near, far])
    }
}
