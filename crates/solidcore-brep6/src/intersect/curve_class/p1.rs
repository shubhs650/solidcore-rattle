// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_geometry7::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_brep1::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_brep2::intersect::curve_class::p1::*;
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

/// Mutable access ([`CurveClassification::set_point_class_parameters_mut`]).
pub struct MutableParams<'g, G>(pub(super) &'g mut G);

impl<O: ClassObject + 'static, G: super::p5::ClassGeometryMut<O>> PointParams<O> for MutableParams<'_, G> {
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
        pc.compute_point_parameters_mut(k, self.0, point)
    }
}

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInBrep6<O: ClassObject + 'static>: Sized {
    fn set_point_class_parameters_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl super::p5::ClassGeometryMut<O>,
        set_mids: bool,
    ) -> Result<()>;
}

impl<O: ClassObject + 'static> CurveClassificationInBrep6<O> for CurveClassification<O> {
    /// [`CurveClassification::set_point_class_parameters`] over topology it may change:
    /// each classification's parameters are computed with
    /// [`PointClassification::compute_point_parameters_mut`] (a face surface's point
    /// solve may make the face's trimmed surface cache, as upstream).
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::set_point_class_parameters`].
    fn set_point_class_parameters_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl super::p5::ClassGeometryMut<O>,
        set_mids: bool,
    ) -> Result<()> {
        self.set_point_class_parameters_in(k, &mut MutableParams(geometry), set_mids)
    }
}
