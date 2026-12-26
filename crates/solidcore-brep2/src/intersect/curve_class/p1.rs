// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_geometry7::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_brep1::intersect::curve_class::p1::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::curve::p3::{local_curve_intersect, PointSolveOptions};
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::labels::CURVE_CLASSIFICATION_TYPE;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{
    ang_tol_rad, eff_zero, eff_zero_param, xsect_tol3d, xsect_tol_3d_from_zones, zone_tol3d,
    zone_tol_3d, ScaledZero, SmallTopoType, UNINIT_TOL,
};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec2, Vec3, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::math::gamma;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::normal_cone::intersection_reach;
use crate::surface::surface::p1::{cache_tolerances, make_surface_cache, map_to_2d_on_curve};
use crate::surface::surface::Surface;
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled;
use crate::EntityRef;

use crate::error::intersect::IntersectFailure;

/// Read-only access ([`CurveClassification::set_point_class_parameters`]).
pub struct ReadOnlyParams<'g, G>(pub(super) &'g G);

impl<O: ClassObject + 'static, G: ClassGeometry<O>> PointParams<O> for ReadOnlyParams<'_, G> {
    type Geometry = G;
    fn geometry(&self) -> &G {
        self.0
    }
    fn compute(
        &mut self,
        k: &Kernel,
        pc: &mut PointClassification<O>,
        point: Point3,
    ) -> Result<()> {
        pc.compute_point_parameters(k, self.0, point)
    }
}

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInBrep2<O: ClassObject + 'static>: Sized {
    fn set_point_class_parameters(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        set_mids: bool,
    ) -> Result<()>;
}

impl<O: ClassObject + 'static> CurveClassificationInBrep2<O> for CurveClassification<O> {
    /// Makes sure every start and end point classification (and every interior one
    /// with `set_mids`) has its object parameters set (`SetPointClassParameters`;
    /// upstream default `bSetMids = FALSE`): the first start and every end from the
    /// curve point at their parameter, every other start copied from the previous end.
    ///
    /// # Errors
    ///
    /// The last failure of the curve evaluations and of
    /// [`PointClassification::compute_point_parameters`] (processing continues past
    /// them, as upstream); [`SolidError::Unported`] at once; an error for a missing
    /// curve where one is evaluated.
    fn set_point_class_parameters(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        set_mids: bool,
    ) -> Result<()> {
        self.set_point_class_parameters_in(k, &mut ReadOnlyParams(geometry), set_mids)
    }
}
