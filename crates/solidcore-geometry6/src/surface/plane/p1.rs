// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::plane::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::plane::p1::*;
pub(crate) use ::solidcore_geometry5::surface::plane::p1::*;

use std::borrow::Cow;

use crate::blend::fillet_section::interval::Ivl;
use crate::curve::contact::NativeSupport;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::iso_curve::IsoCurve;
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_point_distance, plane_point_distance,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_same, scaled_zero, tol3d};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{
    max2, min2, rad_to_deg, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQ, EFF_ZERO_SQRT,
    INFINITE_PARAMETER,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType,
};
use crate::nurbs::knots::Side;
use crate::nurbs::math::MAX_DERIVATIVE;
use crate::surface::surface::p1::{self as surface_p1, SecondDerivatives};
use crate::surface::surface::p2::{Surface, SurfaceKind, PLANE_TYPE};
use crate::surface::surface::p4::FaceTest;
use crate::surface::surface_cache::p1::SurfaceCache;

/// The result of [`Plane::create_iso_parametric_curve`].
#[derive(Debug, Clone)]
pub struct PlaneIsoCurve {
    /// `rpNewIsoCurve`: the 3D iso line.
    pub curve: Line,
    /// `pOptMaxGap3d`: always `0` (the line is exact).
    pub max_gap_3d: f64,
    /// `pOptUVIsoCurve`: the 2D UV line when asked for and built.
    pub uv_iso_curve: Option<Curve>,
}

/// The result of [`Plane::drop_curve`].
#[derive(Debug, Clone)]
pub struct PlaneDropCurve {
    /// `rdMaxDropToSurf`: the largest distance between the curve and its drop.
    pub max_drop_to_surf: f64,
    /// `rdMaxApproxDev`: the deviation of the UV curves from the ideal drop.
    pub max_approx_dev: f64,
    /// `rUVCurves`: the UV curves (none, or one 2D line or B-spline).
    pub uv_curves: Vec<Curve>,
}

/// Methods of [`Plane`] that need more than its own crate has.
pub trait PlaneInGeometry6: Sized {
    fn create_iso_parametric_curve(
        &self,
        surf_param: SurfParamType,
        iso_parameter: f64,
        domain: Option<&Extent2d>,
        uv_iso_curve: bool,
    ) -> Result<PlaneIsoCurve>;
    fn ellipse_projection_inside(
        &self,
        curve: &Curve,
        interval: &Extent1d,
        domain: &Extent2d,
    ) -> bool;
}

impl PlaneInGeometry6 for Plane {
    /// The iso line of the plane at `iso_parameter` in `surf_param`'s direction
    /// (constant `u` for [`SurfParamType::U`], else constant `v`) over the natural
    /// domain or `domain` (`CreateIsoParametricCurve`): a 3D [`Line`] parameterised by
    /// the other parameter. With `uv_iso_curve` the UV line of `SmIsoCurve`
    /// (`CreateUVIsoLine`, built only for constant `u`; its status is ignored) is
    /// returned too.
    ///
    /// # Errors
    ///
    /// Those of [`Line::create_line_segment`] (a degenerate line) and
    /// [`Line::edit_parameterization`].
    fn create_iso_parametric_curve(
        &self,
        surf_param: SurfParamType,
        iso_parameter: f64,
        domain: Option<&Extent2d>,
        uv_iso_curve: bool,
    ) -> Result<PlaneIsoCurve> {
        // get natural or optional domain min/max points
        let uv_domain = self.natural_uv_domain();
        let mut p_min = uv_domain.min();
        let mut p_max = uv_domain.max();
        if let Some(d) = domain {
            p_min = d.min();
            p_max = d.max();
        }

        // when asked - build associated 2d UVTrimCurve line (different parameterization)
        let uv_curve = if uv_iso_curve {
            // define the isoParameter Curve as an object
            let base = self.base_for_query().into_owned();
            let iso = IsoCurve::new(base, surf_param, iso_parameter, true, true);
            // build OptUVIsoCurve (status ignored)
            iso.create_uv_iso_line().ok()
        } else {
            None
        };

        // move min/max points to isoParameter Line endPoints
        let mut line_ivl = Extent1d::new();
        if surf_param == SurfParamType::U {
            p_min.x = iso_parameter;
            p_max.x = iso_parameter;
            let _ = line_ivl.set_min_max(p_min.y, p_max.y);
        } else {
            p_min.y = iso_parameter;
            p_max.y = iso_parameter;
            let _ = line_ivl.set_min_max(p_min.x, p_max.x);
        }

        // evaluate Line 3D endPoints
        let st_pt = self.evaluate_point_fast(p_min);
        let end_pt = self.evaluate_point_fast(p_max);

        // create the line
        let mut line = Line::create_line_segment(3, st_pt, end_pt, None)?;
        line.edit_parameterization(&line_ivl)?;

        Ok(PlaneIsoCurve {
            curve: line,
            max_gap_3d: 0.0,
            uv_iso_curve: uv_curve,
        })
    }

    /// The full analytic ellipse's affine UV image lies strictly in the supplied domain.
    fn ellipse_projection_inside(
        &self,
        curve: &Curve,
        interval: &Extent1d,
        domain: &Extent2d,
    ) -> bool {
        if !matches!(curve.kind(), CurveKind::Ellipse(_))
            || !interval.is_bounded()
            || ![interval.min(), interval.max()]
                .iter()
                .all(|v| v.is_finite())
            || interval.min() > interval.max()
            || !interval.is_contained_by(&curve.natural_interval(), 0.0)
        {
            return false;
        }
        let Some(support) = NativeSupport::curve(curve, interval) else {
            return false;
        };
        [
            (
                self.position.x_axis(),
                self.uv_scale.x,
                domain.u_min(),
                domain.u_max(),
            ),
            (
                self.position.y_axis(),
                self.uv_scale.y,
                domain.v_min(),
                domain.v_max(),
            ),
        ]
        .into_iter()
        .all(|(axis, scale, lo, hi)| {
            if ![scale, lo, hi].iter().all(|v| v.is_finite()) || scale == 0.0 {
                return false;
            }
            let direction = [Ivl::from(axis.x), Ivl::from(axis.y), Ivl::from(axis.z)];
            support
                .project(self.position.origin(), direction)
                .map(|projection| projection / Ivl::from(scale))
                .is_some_and(|uv| uv.is_finite() && lo < uv.lo && uv.hi < hi)
        })
    }
}

/// The `SmBSplineCurve` part of a curve of a B-spline kind (upstream's slicing copy
/// `SmBSplineCurve(crBSplineCurve)`).
pub fn b_spline_part(curve: &Curve) -> Option<&BSplineCurve> {
    match curve.kind() {
        CurveKind::BSpline(b) => Some(b),
        CurveKind::Line(l) => Some(l.base()),
        CurveKind::Ellipse(e) => Some(e.base()),
        CurveKind::Hyperbola(h) => Some(h.base()),
        CurveKind::Parabola(p) => Some(p.base()),
        CurveKind::Hermite(_)
        | CurveKind::Conic(_)
        | CurveKind::Projected(_)
        | CurveKind::Iso(_)
        | CurveKind::Offset(_)
        | CurveKind::CrvInVolume(_)
        | CurveKind::CrvOnSurf(_)
        | CurveKind::TangentField(_)
        | CurveKind::Composite(_) => None,
    }
}
